"""Virtual ELM327 v1.5 adapter over TCP, so OBD-II apps (RealDash, Torque) read the rig live.

Two layers:
- ``handle``: pure command handler. One line in, the adapter's reply out (echo, data lines,
  ``>`` prompt). AT commands plus SAE J1979 modes 01/03/04 and mode 22 (below), answered
  as one ECU on ISO 15765-4 CAN 11-bit 500 kbit/s (protocol 6, response header ``7E8``).
- ``ObdBridge``: a ``Vehicle`` stepped in a background thread paced to the wall clock, and a
  threaded TCP server feeding each client line through ``handle``.

Limits, on purpose: one PID per mode 01 request, no mode 02/09 (``NO DATA``), a bare CR
does not repeat the last command, CAN multi-frame replies are shown without padding bytes.
Common v1.5 setup commands (ATAT1, ATSTxx, ATCAF1, ...) are validated and answered ``OK`` but
change nothing, since the bus is virtual. Only requests to header ``7DF`` (functional) or
``7E0`` (ECU #1) are answered (other ``ATSH`` headers get ``NO DATA``) and the reply always
comes from ``7E8``. ``ATDPN`` says ``A6`` after ``ATSP0``/``ATSPAn`` (auto), otherwise ``6``.

Mode 22 (ReadDataByIdentifier, ISO 14229-1): DIDs próprios do simulador, não Ford. The real
Ford/Marelli DIDs are not public; these sit in the vehicle-manufacturer-specific range
0x2000-0x20FF (never 0xF400-0xF5FF, reserved for standardized OBD data). Request
``22 HH LL`` (exactly one DID), reply ``62 HH LL <data>``; unknown DID -> ``7F 22 31``
(requestOutOfRange), wrong length or non-hex -> ``7F 22 13`` (incorrect length/format).

====== ======================== ============================================ ==========
DID    Name                     Encoding                                     Unit
====== ======================== ============================================ ==========
0x2001 learned ethanol          A * 100 / 255                                %
0x2002 injection pulse          (256A + B) * 0.01                            ms
0x2003 IAC position             256A + B                                     steps
0x2004 actuator status          bit0 pump, 1 fan low, 2 fan high, 3 A/C,     bitfield
                                4 purge active, 5 cold-start relay,
                                6 lambda heater, 7 starter inhibit
0x2005 immobilizer status       0 not fitted, 1 waiting, 2 authorized,       enum
                                3 denied, 4 lockout (never challenge/MAC/ID)
0x2006 lambda target            (256A + B) / 32768                           lambda
0x2007 engine mode              0 off, 1 stopped, 2 crank, 3 idle, 4 run,    enum
                                5 overrun cut, 6 rev limit
====== ======================== ============================================ ==========
"""

import itertools
import logging
import math
import re
import socket
import socketserver
import threading
import time
from collections.abc import Callable, Iterator
from dataclasses import dataclass, replace
from types import TracebackType
from typing import Final, Self

from iaw4cfr.ecu import EngineMode
from iaw4cfr.immobilizer import ImmoStatus
from iaw4cfr.simulator import BARO_KPA, DT_S, Phase, Snapshot, Vehicle, run

logger = logging.getLogger(__name__)

DEFAULT_HOST: Final = "127.0.0.1"  # loopback; the Android emulator reaches it as 10.0.2.2
DEFAULT_PORT: Final = 35000  # usual port of Wi-Fi ELM327 clones
MAX_LINE: Final = 256  # bytes per command line before it is dropped with "?"
MAX_CLIENTS: Final = 4
POLL_S: Final = 0.25  # socket timeout: how fast handlers notice shutdown; send stall limit
IDLE_TIMEOUT_S: Final = 30.0  # a client sending no command line gives its slot back
MAX_LAG_S: Final = 0.5  # simulation further behind the clock than this skips ahead

VERSION: Final = "ELM327 v1.5"
DEVICE: Final = "IAW 4CFR virtual ELM327"
PROTOCOL: Final = "ISO 15765-4 (CAN 11/500)"
PROTOCOL_NUMBER: Final = "6"
CAN_RESPONSE_ID: Final = "7E8"  # ECU #1 physical response ID, 11-bit (ISO 15765-4)
CAN_REQUEST_IDS: Final = frozenset({"7DF", "7E0"})  # functional, ECU #1 physical
CAN_SF_MAX: Final = 7  # data bytes in an ISO-TP single frame

# Key on, crank, then idle; ObdBridge holds the last phase forever.
WARM_IDLE: Final[tuple[Phase, ...]] = (Phase(0.5), Phase(1.5, starter=True), Phase(1.0))


@dataclass(frozen=True, slots=True)
class Settings:
    """Adapter settings changed by AT commands; defaults are the ELM327 power-up ones."""

    echo: bool = True
    headers: bool = False
    spaces: bool = True
    linefeeds: bool = False
    auto_protocol: bool = False  # set by ATSP0 / ATSPAn, only changes the ATDPN reply
    header: str = "7DF"  # ATSH request header


def _byte(value: float, hi: int = 0xFF) -> int:
    """Clamped to 0..hi (inf too); NaN raises ValueError, answered as NO DATA."""
    if math.isnan(value):
        raise ValueError("NaN in snapshot")
    return round(max(0.0, min(float(hi), value)))


def _trim(multiplier: float) -> int:
    """J1979 trim byte: (A - 128) * 100 / 128 %."""
    return _byte((multiplier - 1.0) * 128.0 + 128.0)


def _stft(s: Snapshot) -> int:
    return _trim(s.ecu.fuel_trim)


def _pid01(s: Snapshot) -> bytes:
    # Readiness bytes B/C/D = 0: spark ignition, no monitor reported as supported, because
    # the ECU model has no readiness monitors or drive cycles (see iaw4cfr.diagnostics).
    count = min(len(s.ecu.dtcs_stored), 0x7F)
    return bytes((s.ecu.mil_on << 7 | count, 0, 0, 0))


def _u16(value: float) -> bytes:
    return _byte(value, 0xFFFF).to_bytes(2, "big")


# Mode 01 PID -> data bytes (J1979 formulas inverted). The supported-PID bitmaps derive
# from these keys, so adding a PID here is the only step to advertise it.
PIDS: Final[dict[int, Callable[[Snapshot], bytes]]] = {
    0x01: _pid01,
    # Calculated load approximated as MAP / baro: at WOT an NA engine sits near baro, so
    # this tracks air charge but ignores VE and temperature. A * 100 / 255 %.
    0x04: lambda s: bytes((_byte(s.ecu.map_kpa / BARO_KPA * 255.0),)),
    0x05: lambda s: bytes((_byte(s.ecu.coolant_c + 40.0),)),  # A - 40 °C
    0x06: lambda s: bytes((_stft(s),)),
    0x07: lambda s: bytes((_trim(s.ecu.long_term_trim),)),  # never derived from ethanol
    0x0B: lambda s: bytes((_byte(s.ecu.map_kpa),)),  # A kPa
    0x0C: lambda s: _u16(s.ecu.rpm * 4.0),  # (256A + B) / 4 rpm
    0x0D: lambda s: bytes((_byte(s.engine.vehicle_speed_kmh),)),  # A km/h
    0x0E: lambda s: bytes((_byte((s.ecu.advance_deg + 64.0) * 2.0),)),  # A / 2 - 64 °
    0x0F: lambda s: bytes((_byte(s.ecu.air_temp_c + 40.0),)),  # A - 40 °C
    0x11: lambda s: bytes((_byte(s.ecu.throttle_pct * 255.0 / 100.0),)),  # A * 100 / 255 %
    0x13: lambda s: b"\x03",  # O2 sensors present: bank 1 sensors 1 and 2
    0x14: lambda s: bytes((_byte(s.lambda_v / 0.005), _stft(s))),  # A * 0.005 V, B trim
    # B = 0xFF: no trim uses this sensor (J1979). Downstream sensor is assumed, see engine.
    0x15: lambda s: bytes((_byte(s.lambda2_v / 0.005), 0xFF)),
    0x42: lambda s: _u16(s.ecu.battery_v * 1000.0),  # (256A + B) / 1000 V
}
# A bitmap PID (0x20, 0x40, ...) is itself supported when some PID lies beyond it.
SUPPORTED: Final = frozenset(PIDS) | {b for b in range(0x20, 0x100, 0x20) if max(PIDS) > b}


def bitmap(base: int) -> bytes:
    """Supported-PID bitmap for base+1..base+0x20, MSB first (J1979 PIDs 00/20/40...)."""
    bits = 0
    for pid in SUPPORTED:
        if base < pid <= base + 0x20:
            bits |= 1 << (base + 0x20 - pid)
    return bits.to_bytes(4, "big")


ENGINE_MODE_CODES: Final = {m: i for i, m in enumerate(EngineMode)}  # 0x2007, see table
IMMO_CODES: Final = {ImmoStatus.WAITING: 1, ImmoStatus.AUTHORIZED: 2, ImmoStatus.DENIED: 3}
IMMO_LOCKOUT: Final = 4


def _immo(s: Snapshot) -> bytes:
    """0x2005: status only; the challenge, MAC and key IDs never leave the ECU."""
    if s.ecu.immo_status is None:
        return b"\x00"
    return bytes((IMMO_LOCKOUT if s.ecu.immo_locked_out else IMMO_CODES[s.ecu.immo_status],))


def _actuator_bits(s: Snapshot) -> bytes:
    a = s.ecu.actuators
    flags = (
        a.main_relay,  # also runs the fuel pump (R11)
        a.fan_low,
        a.fan_high,
        a.ac_compressor,
        a.purge_pct > 0.0,
        a.cold_start,
        a.lambda_heater,
        a.starter_inhibit,
    )
    return bytes((sum(on << i for i, on in enumerate(flags)),))


# Mode 22 DID -> data bytes; simulator-specific, not Ford (see the module docstring table).
DIDS: Final[dict[int, Callable[[Snapshot], bytes]]] = {
    0x2001: lambda s: bytes((_byte(s.ecu.ethanol_frac * 255.0),)),
    0x2002: lambda s: _u16(s.ecu.injection_ms * 100.0),
    0x2003: lambda s: _u16(s.ecu.actuators.iac_steps),
    0x2004: _actuator_bits,
    0x2005: _immo,
    0x2006: lambda s: _u16(s.ecu.lambda_target * 32768.0),
    0x2007: lambda s: bytes((ENGINE_MODE_CODES[s.ecu.mode],)),
}
NRC_OUT_OF_RANGE: Final = b"\x7f\x22\x31"  # requestOutOfRange
NRC_BAD_FORMAT: Final = b"\x7f\x22\x13"  # incorrectMessageLengthOrInvalidFormat

DTC_LETTERS: Final = "PCBU"
_HEX: Final = frozenset("0123456789ABCDEF")


def encode_dtc(code: str) -> bytes:
    """SAE J2012 two-byte DTC: letter in the top 2 bits, then the digits ("P0108" -> 01 08)."""
    if (
        len(code) != 5
        or code[0] not in DTC_LETTERS
        or code[1] not in "0123"
        or not (_HEX.issuperset(code[2:]))
    ):
        raise ValueError(f"bad DTC {code!r}")
    value = DTC_LETTERS.index(code[0]) << 14 | int(code[1]) << 12 | int(code[2:], 16)
    return value.to_bytes(2, "big")


def _obd(request: bytes, snap: Snapshot, clear_dtcs: Callable[[], None]) -> bytes | None:
    """J1979 positive response bytes, or None for NO DATA."""
    mode, rest = request[0], request[1:]
    if mode == 0x01 and len(rest) == 1:
        pid = rest[0]
        if pid in PIDS:
            try:
                return bytes((0x41, pid)) + PIDS[pid](snap)
            except ValueError:  # NaN from the model: no value to report
                return None
        if pid == 0 or pid in SUPPORTED:
            return bytes((0x41, pid)) + bitmap(pid)
    elif mode == 0x03 and not rest:
        # Mode 03 = confirmed codes: the ECU's stored list (confirmed since the last clear).
        codes = snap.ecu.dtcs_stored
        return bytes((0x43, len(codes))) + b"".join(map(encode_dtc, codes))
    elif mode == 0x04 and not rest:
        clear_dtcs()
        return b"\x44"
    elif mode == 0x22:
        if len(rest) != 2:
            return NRC_BAD_FORMAT
        did = int.from_bytes(rest, "big")
        if did not in DIDS:
            return NRC_OUT_OF_RANGE
        try:
            return b"\x62" + rest + DIDS[did](snap)
        except ValueError:  # NaN from the model, as mode 01
            return None
    return None


def _frames(data: bytes, s: Settings) -> list[str]:
    """Lines as the ELM327 prints an ISO-TP reply on CAN (single or multi-frame)."""
    sep = " " if s.spaces else ""

    def hx(bs: bytes) -> str:
        return sep.join(f"{b:02X}" for b in bs)

    if len(data) <= CAN_SF_MAX:
        frames = [bytes((len(data),)) + data]
    else:
        n = len(data)
        frames = [bytes((0x10 | n >> 8, n & 0xFF)) + data[:6]]
        chunks = [data[i : i + 7] for i in range(6, n, 7)]
        frames += [bytes((0x20 | i & 0xF,)) + c for i, c in enumerate(chunks, 1)]
        if not s.headers:
            return [f"{n:03X}"] + [
                f"{i & 0xF:X}:{sep}{hx(f[1:] if i else f[2:])}" for i, f in enumerate(frames)
            ]
    if s.headers:
        return [CAN_RESPONSE_ID + sep + hx(f) for f in frames]
    return [hx(frames[0][1:])]


_SWITCHES: Final[dict[str, Callable[[Settings, bool], Settings]]] = {
    "E": lambda s, on: replace(s, echo=on),
    "H": lambda s, on: replace(s, headers=on),
    "S": lambda s, on: replace(s, spaces=on),
    "L": lambda s, on: replace(s, linefeeds=on),
}
# ELM327 v1.5 setup commands accepted with OK and ignored (virtual bus); hex args validated.
_IGNORED: Final = re.compile(
    r"AT[0-2]|ST[0-9A-F]{2}|CAF[01]|CFC[01]|AL|NL|M[01]|AR|SI|FI|KW[01]|BI|PC|D[01]"
    r"|(CRA|CM|CF)([0-9A-F]{3}|[0-9A-F]{8})|CRA|IB(10|48|96)|WM([0-9A-F]{2}){3,6}|SW[0-9A-F]{2}"
)


def _at(cmd: str, s: Settings, snap: Snapshot) -> tuple[Settings, str]:
    """AT command (without the "AT"), -> (new settings, reply line)."""
    if cmd == "Z":
        return Settings(), VERSION
    if cmd == "D":
        return Settings(), "OK"
    if len(cmd) == 2 and cmd[0] in _SWITCHES and cmd[1] in "01":
        return _SWITCHES[cmd[0]](s, cmd[1] == "1"), "OK"
    # SPn / SPAn / TPn / TPAn: accepted, but the protocol stays fixed at 6.
    if re.fullmatch(r"[ST]PA?[0-9A-F]", cmd):
        if cmd[0] == "S":
            s = replace(s, auto_protocol=cmd[2] == "A" or cmd == "SP0")
        return s, "OK"
    if re.fullmatch(r"SH([0-9A-F]{3}|[0-9A-F]{6})", cmd):
        return replace(s, header=cmd[2:]), "OK"
    if _IGNORED.fullmatch(cmd):
        return s, "OK"
    replies = {
        "DP": PROTOCOL,
        "DPN": ("A" if s.auto_protocol else "") + PROTOCOL_NUMBER,
        "RV": f"{snap.ecu.battery_v:.1f}V",
        "I": VERSION,
        "@1": DEVICE,
    }
    return s, replies.get(cmd, "?")


def handle(
    line: str, s: Settings, snap: Snapshot, clear_dtcs: Callable[[], None]
) -> tuple[Settings, str]:
    """One command line -> (new settings, full reply text including echo and prompt).

    The ELM327 ignores spaces and case. ``clear_dtcs`` runs on mode 04.
    """
    echo = line + ("\r\n" if s.linefeeds else "\r") if s.echo else ""
    cmd = "".join(line.split()).upper()
    if cmd.startswith("AT"):
        s, reply = _at(cmd[2:], s, snap)
        lines = [reply]
    elif len(cmd) >= 2 and _HEX.issuperset(cmd):
        if len(cmd) % 2:
            cmd = cmd[:-1]  # trailing response-count digit, e.g. "010C1" from RealDash
        data = None
        if s.header in CAN_REQUEST_IDS:
            data = _obd(bytes.fromhex(cmd), snap, clear_dtcs)
        lines = ["NO DATA"] if data is None else _frames(data, s)
    elif cmd.startswith("22") and s.header in CAN_REQUEST_IDS:
        lines = _frames(NRC_BAD_FORMAT, s)  # non-hex DID: the ECU's NRC, not the adapter "?"
    else:
        lines = ["?"]
    eol = "\r\n" if s.linefeeds else "\r"
    return s, echo + "".join(x + eol for x in lines) + eol + ">"


class _Server(socketserver.ThreadingTCPServer):
    allow_reuse_address = True
    daemon_threads = False
    block_on_close = True  # server_close joins every client thread
    request_queue_size = 16  # listen backlog

    def __init__(
        self, address: tuple[str, int], bridge: "ObdBridge", idle_timeout_s: float
    ) -> None:
        self.bridge = bridge
        self.idle_timeout_s = idle_timeout_s
        self.slots = threading.BoundedSemaphore(MAX_CLIENTS)
        super().__init__(address, _Client)

    def process_request(
        self, request: socket.socket | tuple[bytes, socket.socket], client_address: object
    ) -> None:
        if not self.slots.acquire(blocking=False):
            logger.warning("refused %s: %d clients already connected", client_address, MAX_CLIENTS)
            self.shutdown_request(request)
            return
        try:
            super().process_request(request, client_address)
        except BaseException:
            self.slots.release()
            raise

    def process_request_thread(
        self, request: socket.socket | tuple[bytes, socket.socket], client_address: object
    ) -> None:
        try:
            super().process_request_thread(request, client_address)
        finally:
            self.slots.release()


class _Client(socketserver.BaseRequestHandler):
    server: _Server

    def handle(self) -> None:
        sock = self.request
        assert isinstance(sock, socket.socket)
        sock.settimeout(POLL_S)
        bridge = self.server.bridge
        settings = Settings()
        buf = bytearray()
        dropping = False  # inside an overlong line: skip until its terminator
        # Only complete command lines count as activity, so stray bytes cannot hold a slot.
        idle_deadline = time.monotonic() + self.server.idle_timeout_s
        logger.info("client %s connected", self.client_address)
        try:
            while not bridge.stopping.is_set():
                if time.monotonic() >= idle_deadline:
                    logger.info("client %s idle, dropping", self.client_address)
                    return
                try:
                    chunk = sock.recv(512)
                except TimeoutError:
                    continue
                if not chunk:
                    return
                for b in chunk:
                    if b in b"\r\n":
                        if buf and not dropping:
                            if bridge.stopping.is_set():
                                return  # do not work through a queued burst on shutdown
                            idle_deadline = time.monotonic() + self.server.idle_timeout_s
                            line = buf.decode("ascii")
                            settings, reply = handle(
                                line, settings, bridge.snapshot, bridge.clear_dtcs
                            )
                            sock.sendall(reply.encode("ascii"))
                        buf.clear()
                        dropping = False
                    elif 0x20 <= b < 0x7F and not dropping:  # printable ASCII only
                        buf.append(b)
                        if len(buf) > MAX_LINE:
                            buf.clear()
                            dropping = True
                            sock.sendall(b"?\r\r>")
        except OSError as e:  # reset, broken pipe, or a reader too slow (send timeout)
            logger.info("client %s dropped: %s", self.client_address, e)
        finally:
            logger.info("client %s disconnected", self.client_address)


class ObdBridge:
    """Vehicle stepped in real time plus the TCP adapter. Use as a context manager.

    Plays ``phases`` and then holds the last phase's driver inputs forever.
    """

    def __init__(
        self,
        vehicle: Vehicle,
        phases: tuple[Phase, ...],
        *,
        host: str = DEFAULT_HOST,
        port: int = DEFAULT_PORT,
        idle_timeout_s: float = IDLE_TIMEOUT_S,
    ) -> None:
        self.stopping = threading.Event()
        self._vehicle = vehicle
        self._cond = threading.Condition()  # guards vehicle and snapshot
        self._steps: Iterator[Snapshot] = itertools.chain(
            run(vehicle, phases), iter(vehicle.step, None)
        )
        self._snap = next(self._steps)
        self._server = _Server(
            (host, port), self, idle_timeout_s
        )  # binds now: errors surface to the caller
        self._threads = [
            threading.Thread(target=self._simulate, name="obd-sim"),
            threading.Thread(
                target=self._server.serve_forever, kwargs={"poll_interval": 0.1}, name="obd-tcp"
            ),
        ]

    @property
    def address(self) -> tuple[str, int]:
        host, port = self._server.server_address[:2]
        assert isinstance(host, str) and isinstance(port, int)
        return host, port

    @property
    def snapshot(self) -> Snapshot:
        with self._cond:
            return self._snap

    def clear_dtcs(self) -> None:
        """Scan-tool clear: codes and MIL only; an injected fault stays and re-confirms."""
        with self._cond:
            self._vehicle.ecu.clear_dtcs()
            # Wait one step so a mode 03 right after this sees the cleared list.
            before = self._snap
            self._cond.wait_for(
                lambda: self._snap is not before or self.stopping.is_set(), timeout=POLL_S
            )

    def _simulate(self) -> None:
        due = time.monotonic()
        while not self.stopping.wait(max(0.0, due - time.monotonic())):
            with self._cond:
                self._snap = next(self._steps)
                self._cond.notify_all()
            due += DT_S
            now = time.monotonic()
            if now - due > MAX_LAG_S:
                logger.warning("simulation %.2f s behind the clock, skipping ahead", now - due)
                due = now

    def start(self) -> None:
        for t in self._threads:
            t.start()

    def close(self) -> None:
        self.stopping.set()
        with self._cond:
            self._cond.notify_all()  # wake a mode 04 waiting for a step that will not come
        if self._threads[1].is_alive():
            self._server.shutdown()  # blocks forever if serve_forever never ran
        self._server.server_close()
        for t in self._threads:
            if t.is_alive():
                t.join()

    def __enter__(self) -> Self:
        self.start()
        return self

    def __exit__(
        self,
        exc_type: type[BaseException] | None,
        exc: BaseException | None,
        tb: TracebackType | None,
    ) -> None:
        self.close()
