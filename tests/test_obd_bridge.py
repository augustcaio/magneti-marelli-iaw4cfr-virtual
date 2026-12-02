import dataclasses
import socket
import threading
from collections.abc import Iterator
from typing import Any

import pytest

from iaw4cfr import diagnostics
from iaw4cfr.cli import main
from iaw4cfr.obd_bridge import (
    MAX_CLIENTS,
    MAX_LINE,
    PIDS,
    WARM_IDLE,
    ObdBridge,
    Settings,
    encode_dtc,
    handle,
)
from iaw4cfr.simulator import DT_S, SCENARIOS, Phase, Snapshot, Vehicle, run

QUIET = Settings(echo=False)


def warm_idle() -> Vehicle:
    v = Vehicle()
    v.warm()
    for _ in run(v, WARM_IDLE):
        pass
    return v


@pytest.fixture(scope="module")
def base() -> Snapshot:
    v = warm_idle()
    return v.step()


def snap(base: Snapshot, *, engine: dict[str, Any] | None = None, **ecu: Any) -> Snapshot:
    lam = ecu.pop("lambda_v", base.lambda_v)
    return Snapshot(
        dataclasses.replace(base.engine, **(engine or {})),
        dataclasses.replace(base.ecu, **ecu),
        lam,
    )


def no_clear() -> None:
    raise AssertionError("clear_dtcs must only run on mode 04")


def ask(line: str, s: Snapshot, settings: Settings = QUIET) -> list[str]:
    """Reply lines without echo and prompt."""
    _, text = handle(line, settings, s, no_clear)
    assert text.endswith("\r\r>")
    return text[: -len("\r\r>")].split("\r")


# --- AT commands ---------------------------------------------------------------------


@pytest.mark.parametrize(
    ("cmd", "reply", "changed"),
    [
        ("ATZ", "ELM327 v1.5", {}),
        ("ATD", "OK", {}),
        ("ATE0", "OK", {"echo": False}),
        ("ATE1", "OK", {}),
        ("ATH1", "OK", {"headers": True}),
        ("ATH0", "OK", {}),
        ("ATS0", "OK", {"spaces": False}),
        ("ATS1", "OK", {}),
        ("ATL1", "OK", {"linefeeds": True}),
        ("ATL0", "OK", {}),
        ("ATSP0", "OK", {}),
        ("ATSP6", "OK", {}),
        ("ATSPA6", "OK", {}),
        ("ATTP6", "OK", {}),
        ("ATTPA6", "OK", {}),
        ("ATDP", "ISO 15765-4 (CAN 11/500)", {}),
        ("ATDPN", "6", {}),
        ("ATI", "ELM327 v1.5", {}),
        ("AT@1", "IAW 4CFR virtual ELM327", {}),
        ("at sp 6", "OK", {}),  # the ELM ignores spaces and case
        ("ATE2", "?", {}),
        ("ATSP", "?", {}),
        ("ATSPG", "?", {}),
        ("ATMA", "?", {}),
        ("AT", "?", {}),
    ],
)
def test_at_commands(cmd: str, reply: str, changed: dict[str, bool], base: Snapshot) -> None:
    start = Settings()
    s, text = handle(cmd, start, base, no_clear)
    eol = "\r\n" if s.linefeeds else "\r"  # ATL1 applies to its own reply
    assert text == f"{cmd}\r{reply}{eol}{eol}>"  # echo on by default
    assert s == dataclasses.replace(start, **changed)


def test_atz_and_atd_restore_defaults(base: Snapshot) -> None:
    changed = Settings(echo=False, headers=True, spaces=False, linefeeds=True)
    assert handle("ATZ", changed, base, no_clear)[0] == Settings()
    assert handle("ATD", changed, base, no_clear)[0] == Settings()


def test_atrv_reads_ecu_battery(base: Snapshot) -> None:
    assert ask("ATRV", snap(base, battery_v=13.84)) == ["13.8V"]


def test_echo_off_applies_after_the_command(base: Snapshot) -> None:
    s, text = handle("ATE0", Settings(), base, no_clear)
    assert text == "ATE0\rOK\r\r>"
    assert handle("ATI", s, base, no_clear)[1] == "ELM327 v1.5\r\r>"


def test_linefeeds(base: Snapshot) -> None:
    assert handle("ATI", Settings(linefeeds=True), base, no_clear)[1] == (
        "ATI\r\nELM327 v1.5\r\n\r\n>"
    )


# --- Mode 01 PIDs ----------------------------------------------------------------------


@pytest.mark.parametrize(
    ("req", "fields", "expected"),
    [
        ("0101", {"mil_on": False, "dtcs_stored": ()}, "41 01 00 00 00 00"),
        ("0101", {"mil_on": True, "dtcs_stored": ("P0108",)}, "41 01 81 00 00 00"),
        ("0101", {"mil_on": False, "dtcs_stored": ("P0108", "P0118")}, "41 01 02 00 00 00"),
        ("0104", {"map_kpa": 40.0}, "41 04 66"),  # 0.40 * 255 = 102
        ("0104", {"map_kpa": 100.0}, "41 04 FF"),
        ("0104", {"map_kpa": 150.0}, "41 04 FF"),  # clamps
        ("0105", {"coolant_c": 90.0}, "41 05 82"),  # 90 + 40 = 130
        ("0105", {"coolant_c": -50.0}, "41 05 00"),
        ("0105", {"coolant_c": 300.0}, "41 05 FF"),
        ("0106", {"fuel_trim": 1.0}, "41 06 80"),
        ("0106", {"fuel_trim": 1.1}, "41 06 8D"),  # +10 %: 128 + 12.8 = 140.8
        ("0106", {"fuel_trim": 0.75}, "41 06 60"),  # -25 %: 128 - 32 = 96
        ("0106", {"fuel_trim": 0.0}, "41 06 00"),  # -100 %
        ("0106", {"fuel_trim": 3.0}, "41 06 FF"),  # clamps
        ("010B", {"map_kpa": 35.0}, "41 0B 23"),
        ("010B", {"map_kpa": 300.0}, "41 0B FF"),
        ("010C", {"rpm": 870.25}, "41 0C 0D 99"),  # 3481
        ("010C", {"rpm": 0.0}, "41 0C 00 00"),
        ("010C", {"rpm": 20000.0}, "41 0C FF FF"),
        ("010E", {"advance_deg": 10.0}, "41 0E 94"),  # (10 + 64) * 2 = 148
        ("010E", {"advance_deg": -64.0}, "41 0E 00"),
        ("010E", {"advance_deg": -70.0}, "41 0E 00"),
        ("010E", {"advance_deg": 70.0}, "41 0E FF"),
        ("010F", {"air_temp_c": 25.0}, "41 0F 41"),
        ("010F", {"air_temp_c": -40.0}, "41 0F 00"),
        ("0111", {"throttle_pct": 40.0}, "41 11 66"),
        ("0111", {"throttle_pct": 100.0}, "41 11 FF"),
        ("0111", {"throttle_pct": 0.0}, "41 11 00"),
        ("0114", {"lambda_v": 0.45, "fuel_trim": 1.0}, "41 14 5A 80"),
        ("0114", {"lambda_v": 0.8, "fuel_trim": 0.9}, "41 14 A0 73"),  # 160; 128 - 12.8
        ("0114", {"lambda_v": 2.0, "fuel_trim": 1.0}, "41 14 FF 80"),
        ("0142", {"battery_v": 14.1}, "41 42 37 14"),  # 14100 mV
        ("0142", {"battery_v": 0.0}, "41 42 00 00"),
    ],
)
def test_pid_encoding(req: str, fields: dict[str, Any], expected: str, base: Snapshot) -> None:
    assert ask(req, snap(base, **fields)) == [expected]


@pytest.mark.parametrize(("kmh", "expected"), [(0.0, "00"), (87.4, "57"), (300.0, "FF")])
def test_pid_speed(kmh: float, expected: str, base: Snapshot) -> None:
    assert ask("010D", snap(base, engine={"vehicle_speed_kmh": kmh})) == [f"41 0D {expected}"]


def test_real_idle_values_are_sane(base: Snapshot) -> None:
    rpm = bytes.fromhex(ask("010C", base)[0])
    assert 700 < int.from_bytes(rpm[2:]) / 4 < 1000
    o2 = bytes.fromhex(ask("0114", base)[0])
    assert o2[2] == round(base.lambda_v / 0.005)


def decode_bitmap(line: str, base_pid: int) -> set[int]:
    data = bytes.fromhex(line)
    assert data[:2] == bytes((0x41, base_pid))
    bits = int.from_bytes(data[2:])
    return {base_pid + 0x20 - i for i in range(32) if bits >> i & 1}


def test_bitmaps_match_implemented_pids(base: Snapshot) -> None:
    assert ask("0100", base) == ["41 00 9C 3E 90 01"]  # hand-computed for the set below
    assert ask("0120", base) == ["41 20 00 00 00 01"]
    assert ask("0140", base) == ["41 40 40 00 00 00"]
    advertised = set().union(*(decode_bitmap(ask(f"01{b:02X}", base)[0], b) for b in (0, 32, 64)))
    assert advertised == set(PIDS) | {0x20, 0x40}
    assert set(PIDS) == {0x01, 0x04, 0x05, 0x06, 0x0B, 0x0C, 0x0D, 0x0E, 0x0F, 0x11, 0x14, 0x42}
    assert ask("0160", base) == ["NO DATA"]  # not advertised in 0140


@pytest.mark.parametrize("req", ["0107", "0110", "0143", "0902", "0200", "22F190", "0A", "010C0D"])
def test_unsupported_requests_have_no_data(req: str, base: Snapshot) -> None:
    assert ask(req, base) == ["NO DATA"]


@pytest.mark.parametrize("req", ["HELLO", "0", "01 0G", "ÀT"])
def test_garbage_is_question_mark(req: str, base: Snapshot) -> None:
    assert ask(req, base) == ["?"]


def test_trailing_response_count_digit(base: Snapshot) -> None:
    assert ask("010C1", base) == ask("010C", base)


# --- Formatting ------------------------------------------------------------------------


@pytest.mark.parametrize(
    ("headers", "spaces", "expected"),
    [
        (False, True, "41 0C 0D 99"),
        (False, False, "410C0D99"),
        (True, True, "7E8 04 41 0C 0D 99"),
        (True, False, "7E804410C0D99"),
    ],
)
def test_headers_and_spaces(headers: bool, spaces: bool, expected: str, base: Snapshot) -> None:
    settings = Settings(echo=False, headers=headers, spaces=spaces)
    assert ask("010C", snap(base, rpm=870.25), settings) == [expected]


# --- Mode 03 / 04 ------------------------------------------------------------------------


@pytest.mark.parametrize(
    ("code", "expected"),
    [("P0108", "0108"), ("P0562", "0562"), ("C0123", "4123"), ("B1234", "9234"), ("U3FFF", "FFFF")],
)
def test_encode_dtc(code: str, expected: str) -> None:
    assert encode_dtc(code).hex().upper() == expected


@pytest.mark.parametrize("code", ["P108", "X0108", "P4108", "P01G8", "P0 08", "P01080"])
def test_encode_dtc_rejects_malformed(code: str) -> None:
    with pytest.raises(ValueError):
        encode_dtc(code)


THREE = (diagnostics.P0108, diagnostics.P0118, diagnostics.P0562)


@pytest.mark.parametrize(
    ("codes", "settings", "expected"),
    [
        ((), QUIET, ["43 00"]),
        ((diagnostics.P0108,), QUIET, ["43 01 01 08"]),
        ((diagnostics.P0108,), Settings(echo=False, headers=True), ["7E8 04 43 01 01 08"]),
        # 8 bytes: ISO-TP first frame + one consecutive frame
        (THREE, QUIET, ["008", "0: 43 03 01 08 01 18", "1: 05 62"]),
        (THREE, Settings(echo=False, spaces=False), ["008", "0:430301080118", "1:0562"]),
        (
            THREE,
            Settings(echo=False, headers=True),
            ["7E8 10 08 43 03 01 08 01 18", "7E8 21 05 62"],
        ),
    ],
)
def test_mode03(
    codes: tuple[str, ...], settings: Settings, expected: list[str], base: Snapshot
) -> None:
    assert ask("03", snap(base, dtcs_stored=codes, dtcs_active=()), settings) == expected


def test_mode03_reports_confirmed_not_only_active(base: Snapshot) -> None:
    healed = snap(base, dtcs_stored=(diagnostics.P0108,), dtcs_active=(), mil_on=False)
    assert ask("03", healed) == ["43 01 01 08"]


def test_mode04_clears_codes_but_not_the_fault() -> None:
    sc = SCENARIOS["falha-sensor"]
    v = sc.vehicle()
    last = list(run(v, sc.phases))[-1]
    assert last.ecu.dtcs_stored == (diagnostics.P0108,) and last.ecu.mil_on
    assert ask("03", last) == ["43 01 01 08"]

    _, text = handle("04", QUIET, last, v.ecu.clear_dtcs)
    assert text == "44\r\r>"
    after = v.step()
    assert after.ecu.dtcs_stored == () and not after.ecu.mil_on
    assert ask("03", after) == ["43 00"]
    assert v.fault is not None  # a scan tool cannot fix the wire

    steps = round(diagnostics.CIRCUIT_CONFIRM_S / DT_S) + 2
    for _ in range(steps):
        after = v.step()
    assert after.ecu.dtcs_stored == (diagnostics.P0108,) and after.ecu.mil_on


# --- TCP end to end ----------------------------------------------------------------------


@pytest.fixture
def bridge() -> Iterator[ObdBridge]:
    before = set(threading.enumerate())
    with ObdBridge(warm_idle(), (Phase(1.0),), port=0) as b:
        yield b
    assert set(threading.enumerate()) == before  # clean shutdown, no leaked threads


def connect(b: ObdBridge) -> socket.socket:
    sock = socket.create_connection(b.address, timeout=5.0)
    return sock


def talk(sock: socket.socket, data: bytes) -> str:
    sock.sendall(data)
    out = b""
    while not out.endswith(b">"):
        chunk = sock.recv(1024)
        assert chunk, "server closed the connection"
        out += chunk
    return out.decode("ascii")


def test_default_bind_is_loopback() -> None:
    b = ObdBridge(warm_idle(), (Phase(1.0),), port=0)
    try:
        assert b.address[0] == "127.0.0.1"
    finally:
        b.close()


def test_session(bridge: ObdBridge) -> None:
    with connect(bridge) as sock:
        assert talk(sock, b"ATZ\r") == "ATZ\rELM327 v1.5\r\r>"
        assert talk(sock, b"ATE0\r") == "ATE0\rOK\r\r>"
        rpm_line = talk(sock, b"010C\r").split("\r")[0]
        data = bytes.fromhex(rpm_line)
        assert data[:2] == b"\x41\x0c"
        assert 700 < int.from_bytes(data[2:]) / 4 < 1000
        assert talk(sock, b"03\n") == "43 00\r\r>"  # LF also ends a line
        assert talk(sock, b"04\r") == "44\r\r>"
        assert talk(sock, b"AT\xffI\r\n") == "ELM327 v1.5\r\r>"  # non-ASCII byte ignored


def test_overlong_line_gets_question_mark(bridge: ObdBridge) -> None:
    with connect(bridge) as sock:
        assert talk(sock, b"A" * (MAX_LINE + 50)) == "?\r\r>"
        # the rest of the overlong line is dropped up to its terminator
        assert talk(sock, b"BBB\rATI\r") == "ATI\rELM327 v1.5\r\r>"


def test_fifth_client_is_refused(bridge: ObdBridge) -> None:
    clients = [connect(bridge) for _ in range(MAX_CLIENTS)]
    try:
        for c in clients:
            assert "ELM327" in talk(c, b"ATI\r")
        with connect(bridge) as extra:
            assert extra.recv(16) == b""  # closed straight away
        for c in clients:
            assert talk(c, b"0100\r").startswith("0100\r41 00")
    finally:
        for c in clients:
            c.close()


def test_cli_obd_help(capsys: pytest.CaptureFixture[str]) -> None:
    with pytest.raises(SystemExit) as exc:
        main(["obd", "--help"])
    assert exc.value.code == 0
    out = capsys.readouterr().out
    assert "--porta" in out and "--host" in out and "--cenario" in out
