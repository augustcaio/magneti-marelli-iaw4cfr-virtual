import dataclasses
import math
import socket
import threading
import time
from collections.abc import Iterator
from typing import Any

import pytest

from iaw4cfr import diagnostics
from iaw4cfr.cli import main
from iaw4cfr.ecu import EngineMode
from iaw4cfr.immobilizer import ImmoStatus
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
    lam2 = ecu.pop("lambda2_v", base.lambda2_v)
    act = ecu.pop("act", None)
    if act is not None:
        ecu["actuators"] = dataclasses.replace(base.ecu.actuators, **act)
    return Snapshot(
        dataclasses.replace(base.engine, **(engine or {})),
        dataclasses.replace(base.ecu, **ecu),
        lam,
        lam2,
    )


def no_clear() -> None:
    raise AssertionError("clear_dtcs must only run on mode 04")


def ask(line: str, s: Snapshot, settings: Settings = QUIET) -> list[str]:
    """Reply lines without echo and prompt."""
    _, text = handle(line, settings, s, no_clear)
    assert text.endswith("\r\r>")
    return text[: -len("\r\r>")].split("\r")


# Setup commands accepted and ignored on the virtual bus, and malformed ones.
SETUP_OK = """ATAT0 ATAT1 ATAT2 ATST32 ATSTFF ATCAF0 ATCAF1 ATCFC0 ATCFC1 ATAL ATNL ATM0 ATM1 ATAR
ATSI ATFI ATKW0 ATKW1 ATBI ATPC ATD0 ATD1 ATCRA ATCRA7E8 ATCRA18DAF110 ATCM7FF ATCF7E8 ATIB10
ATIB48 ATIB96 ATWM8110F101 ATSW00 ATSWFF"""
SETUP_BAD = """ATSTZZ ATST1 ATSH7E ATSH7E00 ATSHXYZ ATAT3 ATCAF2 ATCRA7E ATIB12 ATWM8110 ATSW1G
ATM2 ATKW"""

APP_INIT = "ATZ ATE0 ATL0 ATS0 ATH0 ATAT1 ATSP0 ATCAF1 ATSH7E0 ATST32"  # RealDash/Torque style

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
        ("ATSP0", "OK", {"auto_protocol": True}),
        ("ATSP6", "OK", {}),
        ("ATSPA6", "OK", {"auto_protocol": True}),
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
        *((c, "OK", {}) for c in SETUP_OK.split()),
        ("ATWM C133F1 3E", "OK", {}),
        ("ATSH7E0", "OK", {"header": "7E0"}),
        ("ATSH18DB33", "OK", {"header": "18DB33"}),
        *((c, "?", {}) for c in SETUP_BAD.split()),
    ],
)
def test_at_commands(cmd: str, reply: str, changed: dict[str, Any], base: Snapshot) -> None:
    start = Settings()
    s, text = handle(cmd, start, base, no_clear)
    eol = "\r\n" if s.linefeeds else "\r"  # ATL1 applies to its own reply
    assert text == f"{cmd}\r{reply}{eol}{eol}>"  # echo on by default
    assert s == dataclasses.replace(start, **changed)


def test_atz_and_atd_restore_defaults(base: Snapshot) -> None:
    changed = Settings(echo=False, headers=True, spaces=False, linefeeds=True)
    assert handle("ATZ", changed, base, no_clear)[0] == Settings()
    assert handle("ATD", changed, base, no_clear)[0] == Settings()


@pytest.mark.parametrize(
    ("protocol", "dpn"), [(None, "6"), ("ATSP0", "A6"), ("ATSPA6", "A6"), ("ATSP6", "6")]
)
def test_dpn_reports_auto(protocol: str | None, dpn: str, base: Snapshot) -> None:
    s = QUIET if protocol is None else handle(protocol, QUIET, base, no_clear)[0]
    assert ask("ATDPN", base, s) == [dpn]


def test_app_init_sequence_gets_no_question_mark(base: Snapshot) -> None:
    s = Settings()
    for cmd in APP_INIT.split():
        s, text = handle(cmd, s, base, no_clear)
        assert "?" not in text, cmd
    _, text = handle("0100", s, base, no_clear)
    assert text == "41009E3EB801\r\r>"


@pytest.mark.parametrize(("header", "answered"), [("7DF", True), ("7E0", True), ("7E1", False)])
def test_only_ecu1_headers_are_answered(header: str, answered: bool, base: Snapshot) -> None:
    s = handle(f"ATSH{header}", Settings(echo=False, headers=True), base, no_clear)[0]
    reply = ask("010C", snap(base, rpm=870.25), s)
    assert reply == (["7E8 04 41 0C 0D 99"] if answered else ["NO DATA"])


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
        ("0107", {"long_term_trim": 1.0, "ethanol_frac": 1.0}, "41 07 80"),  # not from ethanol
        ("0107", {"long_term_trim": 0.92}, "41 07 76"),  # 128 - 10.24 = 117.76
        ("0107", {"long_term_trim": 1.25}, "41 07 A0"),  # +25 %: 128 + 32
        ("0107", {"long_term_trim": 0.75}, "41 07 60"),
        ("0113", {}, "41 13 03"),  # bank 1 sensors 1 and 2
        ("0115", {"lambda2_v": 0.675}, "41 15 87 FF"),  # 135; B = FF, no trim uses it
        ("0115", {"lambda2_v": 0.0}, "41 15 00 FF"),
        ("0115", {"lambda2_v": 2.0}, "41 15 FF FF"),
        ("0142", {"battery_v": 14.1}, "41 42 37 14"),  # 14100 mV
        ("0142", {"battery_v": 0.0}, "41 42 00 00"),
    ],
)
def test_pid_encoding(req: str, fields: dict[str, Any], expected: str, base: Snapshot) -> None:
    assert ask(req, snap(base, **fields)) == [expected]


@pytest.mark.parametrize(("kmh", "expected"), [(0.0, "00"), (87.4, "57"), (300.0, "FF")])
def test_pid_speed(kmh: float, expected: str, base: Snapshot) -> None:
    assert ask("010D", snap(base, engine={"vehicle_speed_kmh": kmh})) == [f"41 0D {expected}"]


@pytest.mark.parametrize(
    ("req", "fields", "expected"),
    [
        ("010C", {"rpm": math.nan}, "NO DATA"),
        ("010C", {"rpm": math.inf}, "41 0C FF FF"),
        ("0105", {"coolant_c": -math.inf}, "41 05 00"),
        ("0142", {"battery_v": math.nan}, "NO DATA"),
        ("0115", {"lambda2_v": math.nan}, "NO DATA"),
        ("222001", {"ethanol_frac": math.nan}, "NO DATA"),
    ],
)
def test_non_finite_values(req: str, fields: dict[str, Any], expected: str, base: Snapshot) -> None:
    assert ask(req, snap(base, **fields)) == [expected]


def test_real_idle_values_are_sane(base: Snapshot) -> None:
    rpm = bytes.fromhex(ask("010C", base)[0])
    assert 700 < int.from_bytes(rpm[2:]) / 4 < 1000
    o2 = bytes.fromhex(ask("0114", base)[0])
    assert o2[2] == round(base.lambda_v / 0.005)
    o2b = bytes.fromhex(ask("0115", base)[0])
    assert o2b[2] == round(base.lambda2_v / 0.005)
    assert ask("0107", base) == ["41 07 80"]  # flex window still open: LTFT not learned


def decode_bitmap(line: str, base_pid: int) -> set[int]:
    data = bytes.fromhex(line)
    assert data[:2] == bytes((0x41, base_pid))
    bits = int.from_bytes(data[2:])
    return {base_pid + 0x20 - i for i in range(32) if bits >> i & 1}


def test_bitmaps_match_implemented_pids(base: Snapshot) -> None:
    assert ask("0100", base) == ["41 00 9E 3E B8 01"]  # hand-computed for the set below
    assert ask("0120", base) == ["41 20 00 00 00 01"]
    assert ask("0140", base) == ["41 40 40 00 00 00"]
    advertised = set().union(*(decode_bitmap(ask(f"01{b:02X}", base)[0], b) for b in (0, 32, 64)))
    assert advertised == set(PIDS) | {0x20, 0x40}
    assert set(PIDS) == {
        *(0x01, 0x04, 0x05, 0x06, 0x07, 0x0B, 0x0C, 0x0D, 0x0E, 0x0F),
        *(0x11, 0x13, 0x14, 0x15, 0x42),
    }
    assert ask("0160", base) == ["NO DATA"]  # not advertised in 0140


@pytest.mark.parametrize("req", ["0108", "0110", "0143", "0902", "0200", "0A", "010C0D"])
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


# --- Mode 22 -----------------------------------------------------------------------------


@pytest.mark.parametrize(
    ("req", "fields", "expected"),
    [
        ("222001", {"ethanol_frac": 1.0}, "62 20 01 FF"),
        ("222001", {"ethanol_frac": 0.0}, "62 20 01 00"),
        ("222001", {"ethanol_frac": 0.27}, "62 20 01 45"),  # 68.85
        ("222002", {"injection_ms": 2.5}, "62 20 02 00 FA"),  # 250 x 0.01 ms
        ("222002", {"injection_ms": 3.456}, "62 20 02 01 5A"),  # 345.6
        ("222002", {"injection_ms": 0.0}, "62 20 02 00 00"),
        ("222003", {"act": {"iac_steps": 120}}, "62 20 03 00 78"),
        ("222003", {"act": {"iac_steps": 300}}, "62 20 03 01 2C"),
        ("222006", {"lambda_target": 1.0}, "62 20 06 80 00"),  # 32768
        ("222006", {"lambda_target": 0.8}, "62 20 06 66 66"),  # 26214.4
        ("222006", {"lambda_target": 3.0}, "62 20 06 FF FF"),  # clamps
        ("222007", {"mode": EngineMode.OFF}, "62 20 07 00"),
        ("222007", {"mode": EngineMode.STOPPED}, "62 20 07 01"),
        ("222007", {"mode": EngineMode.CRANK}, "62 20 07 02"),
        ("222007", {"mode": EngineMode.IDLE}, "62 20 07 03"),
        ("222007", {"mode": EngineMode.RUN}, "62 20 07 04"),
        ("222007", {"mode": EngineMode.OVERRUN_CUT}, "62 20 07 05"),
        ("222007", {"mode": EngineMode.REV_LIMIT}, "62 20 07 06"),
    ],
)
def test_did_encoding(req: str, fields: dict[str, Any], expected: str, base: Snapshot) -> None:
    assert ask(req, snap(base, **fields)) == [expected]


ACT_OFF = dict.fromkeys(
    (
        "main_relay",
        "fan_low",
        "fan_high",
        "ac_compressor",
        "cold_start",
        "lambda_heater",
        "starter_inhibit",
    ),
    False,
) | {"purge_pct": 0.0}


@pytest.mark.parametrize(
    ("on", "expected"),
    [
        ({}, "00"),
        ({"main_relay": True}, "01"),
        ({"fan_low": True}, "02"),
        ({"fan_high": True}, "04"),
        ({"ac_compressor": True}, "08"),
        ({"purge_pct": 12.5}, "10"),
        ({"cold_start": True}, "20"),
        ({"lambda_heater": True}, "40"),
        ({"starter_inhibit": True}, "80"),
        ({"main_relay": True, "lambda_heater": True, "fan_high": True}, "45"),
    ],
)
def test_did_actuator_bits(on: dict[str, Any], expected: str, base: Snapshot) -> None:
    assert ask("222004", snap(base, act=ACT_OFF | on)) == [f"62 20 04 {expected}"]


@pytest.mark.parametrize(
    ("status", "locked", "expected"),
    [
        (None, False, "00"),
        (ImmoStatus.WAITING, False, "01"),
        (ImmoStatus.AUTHORIZED, False, "02"),
        (ImmoStatus.DENIED, False, "03"),
        (ImmoStatus.DENIED, True, "04"),
        (ImmoStatus.WAITING, True, "04"),  # key off during lockout
    ],
)
def test_did_immobilizer(
    status: ImmoStatus | None, locked: bool, expected: str, base: Snapshot
) -> None:
    s = snap(base, immo_status=status, immo_locked_out=locked, immo_challenge=bytes(16))
    assert ask("222005", s) == [f"62 20 05 {expected}"]  # one status byte, never the challenge


@pytest.mark.parametrize(
    ("req", "expected"),
    [
        ("22F190", "7F 22 31"),  # VIN DID: not served
        ("222000", "7F 22 31"),
        ("222008", "7F 22 31"),
        ("2220FF", "7F 22 31"),
        ("22F400", "7F 22 31"),  # standardized OBD range: not used
        ("22", "7F 22 13"),
        ("2220", "7F 22 13"),
        ("22200", "7F 22 13"),  # odd digit dropped as a response count -> 2220
        ("22200101", "7F 22 13"),  # two DIDs
        ("2220012002", "7F 22 13"),
        ("22ZZZZ", "7F 22 13"),
        ("22 20 0G", "7F 22 13"),
        ("22-2001", "7F 22 13"),
    ],
)
def test_mode22_negative_responses(req: str, expected: str, base: Snapshot) -> None:
    assert ask(req, base) == [expected]


def test_mode22_other_header_is_not_answered(base: Snapshot) -> None:
    s = handle("ATSH7E1", QUIET, base, no_clear)[0]
    assert ask("222001", base, s) == ["NO DATA"]
    assert ask("22ZZZZ", base, s) == ["?"]


@pytest.mark.parametrize(
    ("headers", "spaces", "req", "expected"),
    [
        (False, False, "222001", "622001FF"),
        (True, True, "222001", "7E8 04 62 20 01 FF"),
        (True, False, "222001", "7E804622001FF"),
        (True, True, "22F190", "7E8 03 7F 22 31"),
        (True, False, "2220", "7E8037F2213"),
        (True, True, "22ZZ", "7E8 03 7F 22 13"),
    ],
)
def test_mode22_headers_and_spaces(
    headers: bool, spaces: bool, req: str, expected: str, base: Snapshot
) -> None:
    settings = Settings(echo=False, headers=headers, spaces=spaces)
    assert ask(req, snap(base, ethanol_frac=1.0), settings) == [expected]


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


def test_session_mode22_dids() -> None:
    v = Vehicle(immobilizer=True)
    v.warm()
    for _ in run(v, WARM_IDLE):
        pass
    with ObdBridge(v, (Phase(1.0),), port=0) as b, connect(b) as sock:
        assert talk(sock, b"ATE0\r") == "ATE0\rOK\r\r>"
        ethanol = bytes.fromhex(talk(sock, b"222001\r").split("\r")[0])
        assert ethanol[:3] == b"\x62\x20\x01" and len(ethanol) == 4
        assert ethanol[3] <= 5  # gasoline tank, learned blend stays near 0
        assert talk(sock, b"222005\r") == "62 20 05 02\r\r>"  # authorized key
        assert talk(sock, b"22F190\r") == "7F 22 31\r\r>"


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


def test_close_is_fast_after_mode04_burst() -> None:
    b = ObdBridge(warm_idle(), (Phase(1.0),), port=0)
    b.start()
    sock = connect(b)
    try:
        sock.sendall(b"04\r" * 170)  # one 510-byte chunk of queued clears
        assert sock.recv(64)  # the burst is being processed
        t0 = time.monotonic()
        b.close()
        assert time.monotonic() - t0 < 1.0
    finally:
        sock.close()
        b.close()


def test_ignored_bytes_do_not_keep_a_slot() -> None:
    with (
        ObdBridge(warm_idle(), (Phase(1.0),), port=0, idle_timeout_s=0.6) as b,
        connect(b) as sock,
    ):
        assert "ELM327" in talk(sock, b"ATI\r")
        t0 = time.monotonic()
        sock.settimeout(0.1)
        closed = False
        while not closed and time.monotonic() - t0 < 3.0:
            try:
                sock.sendall(b"\x00")  # never a command line
                closed = sock.recv(16) == b""
            except TimeoutError:
                pass
            except OSError:  # reset after the server closed
                closed = True
        assert closed
        assert 0.5 < time.monotonic() - t0 < 2.0


def test_slots_are_freed(bridge: ObdBridge) -> None:
    clients = [connect(bridge) for _ in range(MAX_CLIENTS)]
    try:
        for c in clients:
            assert "ELM327" in talk(c, b"ATI\r")
        clients.pop().close()
        deadline = time.monotonic() + 2.0
        while True:  # the server notices the close on its next poll
            with connect(bridge) as fifth:
                try:
                    assert talk(fifth, b"ATI\r").endswith("ELM327 v1.5\r\r>")
                    break
                except AssertionError:
                    assert time.monotonic() < deadline
                    time.sleep(0.1)
    finally:
        for c in clients:
            c.close()


def test_slot_freed_after_idle_drop() -> None:
    with ObdBridge(warm_idle(), (Phase(1.0),), port=0, idle_timeout_s=0.5) as b:
        idle = [connect(b) for _ in range(MAX_CLIENTS)]
        try:
            for c in idle:
                assert "ELM327" in talk(c, b"ATI\r")
            time.sleep(1.0)  # all four are dropped
            with connect(b) as fifth:
                assert talk(fifth, b"ATI\r").endswith("ELM327 v1.5\r\r>")
        finally:
            for c in idle:
                c.close()


@pytest.mark.parametrize("host", ["", "   "])
def test_cli_obd_rejects_blank_host(host: str, capsys: pytest.CaptureFixture[str]) -> None:
    with pytest.raises(SystemExit) as exc:
        main(["obd", "--host", host])
    assert exc.value.code == 2
    assert "endereço vazio" in capsys.readouterr().err


def test_cli_obd_help(capsys: pytest.CaptureFixture[str]) -> None:
    with pytest.raises(SystemExit) as exc:
        main(["obd", "--help"])
    assert exc.value.code == 0
    out = capsys.readouterr().out
    assert "--porta" in out and "--host" in out and "--cenario" in out
