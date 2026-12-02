import dataclasses
import itertools
from typing import Any

import pytest

from iaw4cfr import actuators as act
from iaw4cfr import ecu, engine
from iaw4cfr.actuators import ActuatorCommands, ActuatorState
from iaw4cfr.ecu import EngineMode as M
from iaw4cfr.pinout import PINS, Direction

DT = 0.01
IDLE: dict[str, Any] = {"running": True, "idle": True, "rpm": engine.IDLE_RPM}
CRANK: dict[str, Any] = {"cranking": True, "rpm": engine.CRANK_RPM}
KEY_OFF = ActuatorState()


def step(
    state: ActuatorState = KEY_OFF, dt_s: float = DT, **kw: Any
) -> tuple[ActuatorState, ActuatorCommands]:
    args: dict[str, Any] = {
        "ignition_on": True,
        "cranking": False,
        "running": False,
        "idle": False,
        "rpm": 0.0,
        "coolant_c": 90.0,
        "throttle_pct": 0.0,
        "ethanol_frac": 0.0,
        "closed_loop": False,
        "combustion": False,
        "injection_ms": 2.5,
        "advance_deg": 12.0,
    }
    return act.actuator_step(state, dt_s, **(args | kw))


def test_by_pin_covers_every_driven_output_pin() -> None:
    _, cmd = step(**IDLE, combustion=True)
    pins = cmd.by_pin()
    assert all(PINS[n].direction is Direction.OUTPUT for n in pins)
    expected = {71, 79, 78, 72, 59, 66, 57, 58, 64, 65, 15, 31, 38, 40, 14, 41, 52, 1}
    assert set(pins) == expected  # 8 panel, 42 thermostat, 60/68 5 V refs left out


def test_injector_pins_follow_pinout_cylinder_numbers() -> None:
    for cyl, n in enumerate(act.INJECTOR_PINS, start=1):
        assert PINS[n].function == f"Eletroinjetor {cyl}"


def test_coil_pairs_are_360_deg_apart_in_firing_order() -> None:
    assert dict(zip(act.COIL_PINS, act.COIL_PAIRS, strict=True)) == {59: (1, 4), 66: (2, 3)}
    for a, b in act.COIL_PAIRS:
        gap = act.FIRING_ORDER.index(b) - act.FIRING_ORDER.index(a)
        assert abs(gap) == 2  # half of four cylinders = 360 crank deg


def test_injection_and_spark_follow_combustion() -> None:
    _, cmd = step(**IDLE, combustion=True, injection_ms=3.1)
    assert cmd.injector_ms == (3.1,) * 4
    assert cmd.coil_dwell_ms == (act.DWELL_MS,) * 2
    assert cmd.coil_advance_deg == (12.0, 12.0)
    assert cmd.injection_sequential
    _, cmd = step(**IDLE, combustion=False, injection_ms=3.1)
    assert cmd.injector_ms == (0.0,) * 4
    assert cmd.coil_dwell_ms == (0.0, 0.0)
    _, cmd = step(**CRANK, combustion=True)
    assert not cmd.injection_sequential


def test_pump_timeline_prime_stall_crank_keyoff() -> None:
    s, cmd = step()
    assert cmd.main_relay  # prime
    for _ in range(round(act.PUMP_PRIME_S / DT) - 2):
        s, cmd = step(s)
    assert cmd.main_relay
    s, cmd = step(s, dt_s=0.05)
    assert not cmd.main_relay  # prime done, engine stopped
    s, cmd = step(s, dt_s=10.0)
    assert not cmd.main_relay  # never re-primes with key held on
    s, cmd = step(s, **CRANK)
    assert cmd.main_relay
    s, cmd = step(s, **IDLE)
    assert cmd.main_relay
    s, cmd = step(s)
    assert not cmd.main_relay  # stall
    s, cmd = step(s, ignition_on=False)
    assert not cmd.main_relay
    s, cmd = step(s)
    assert cmd.main_relay  # new key cycle primes again


def test_starter_inhibit_and_immobilizer_seam() -> None:
    assert not step(**CRANK)[1].starter_inhibit
    assert step(**IDLE)[1].starter_inhibit
    assert step(start_allowed=False)[1].starter_inhibit
    assert not step(ignition_on=False, start_allowed=False)[1].starter_inhibit


@pytest.mark.parametrize(
    ("kw", "expected"),
    [
        ({**CRANK, "ethanol_frac": 1.0, "coolant_c": 10.0}, True),
        ({**CRANK, "ethanol_frac": 1.0, "coolant_c": 30.0}, False),
        ({**CRANK, "ethanol_frac": 0.3, "coolant_c": 10.0}, False),
        ({**IDLE, "ethanol_frac": 1.0, "coolant_c": 10.0}, False),
        ({"ethanol_frac": 1.0, "coolant_c": 10.0}, False),
    ],
)
def test_cold_start_only_cranking_cold_on_ethanol(kw: dict[str, Any], expected: bool) -> None:
    assert step(**kw)[1].cold_start is expected


@pytest.mark.parametrize(
    ("field", "on_c", "off_c"),
    [
        ("fan_low", act.FAN_LOW_ON_C, act.FAN_LOW_OFF_C),
        ("fan_high", act.FAN_HIGH_ON_C, act.FAN_HIGH_OFF_C),
    ],
)
def test_fan_hysteresis_both_edges(field: str, on_c: float, off_c: float) -> None:
    mid = (on_c + off_c) / 2
    s, cmd = step(coolant_c=mid)
    assert not getattr(cmd, field)  # rising: holds off between thresholds
    s, cmd = step(s, coolant_c=on_c)
    assert getattr(cmd, field)
    s, cmd = step(s, coolant_c=mid)
    assert getattr(cmd, field)  # falling: holds on between thresholds
    s, cmd = step(s, coolant_c=off_c)
    assert not getattr(cmd, field)


def test_ac_request_forces_low_fan_and_compressor() -> None:
    _, cmd = step(**IDLE, coolant_c=60.0, ac_request=True)
    assert cmd.fan_low
    assert cmd.ac_compressor
    assert not cmd.fan_high
    assert not step(**IDLE, coolant_c=60.0)[1].ac_compressor


@pytest.mark.parametrize(
    "kw",
    [
        CRANK,
        {**IDLE, "throttle_pct": act.AC_WOT_PCT},
        {**IDLE, "coolant_c": act.AC_CUT_COOLANT_C},
        {"ignition_on": False},
    ],
)
def test_ac_cut_conditions(kw: dict[str, Any]) -> None:
    assert not step(**(kw | {"ac_request": True}))[1].ac_compressor


def test_purge_only_in_closed_loop_and_heater_while_running() -> None:
    assert step(**IDLE, closed_loop=False)[1].purge_pct == 0.0
    assert step(**IDLE, closed_loop=True)[1].purge_pct == act.PURGE_DUTY_PCT
    assert step(**IDLE)[1].lambda_heater
    assert not step(**CRANK)[1].lambda_heater
    assert not step()[1].lambda_heater


def test_iac_phase_cycles_through_four_full_steps() -> None:
    seq = [act.iac_phase(n) for n in range(9)]
    assert seq[:4] == list(act.IAC_PHASES)
    assert seq[4:8] == seq[:4]
    for prev, cur in itertools.pairwise(seq):
        assert sum(a != b for a, b in zip(prev, cur, strict=True)) == 2  # one coil flips
        assert cur[0] != cur[1] and cur[2] != cur[3]  # each coil driven, never shorted


def test_iac_integrates_rpm_error_in_idle_and_parks_at_key_off() -> None:
    s, cmd = step()
    assert cmd.iac_steps == act.IAC_PARK_STEPS
    s, low = step(s, dt_s=1.0, **(IDLE | {"rpm": engine.IDLE_RPM - 200.0}))
    assert low.iac_steps > act.IAC_PARK_STEPS  # opens when idle sags
    s, held = step(s, dt_s=1.0, running=True, rpm=3000.0)
    assert held.iac_steps == low.iac_steps  # holds outside IDLE
    s, _ = step(s, dt_s=1000.0, **(IDLE | {"rpm": 3000.0}))
    assert s.iac_steps == 0.0  # clamped
    _, parked = step(s, ignition_on=False)
    assert parked.iac_steps == act.IAC_PARK_STEPS
    assert parked.iac_phase == act.IAC_OFF
    _, resumed = step(s)
    assert resumed.iac_phase == act.iac_phase(act.IAC_PARK_STEPS)  # resumes from park


def test_key_off_drives_no_output_pin() -> None:
    cold = step(ignition_on=False)[1].by_pin()
    assert not any(cold.values()), cold
    s, _ = step(**IDLE, combustion=True, closed_loop=True, coolant_c=110.0, ac_request=True)
    s, off = step(s, ignition_on=False)
    assert not any(off.by_pin().values()), off.by_pin()
    assert s.iac_steps == act.IAC_PARK_STEPS
    eng = engine.Engine(ambient_c=25.0, baro_kpa=100.0)
    cold_ecu = run(eng, ecu.Ecu(), DT, ignition_on=False)[-1].actuators.by_pin()
    assert not any(cold_ecu.values()), cold_ecu


def test_dt_validation() -> None:
    with pytest.raises(ValueError):
        step(dt_s=0.0)


# --- Closed loop: engine model <-> Ecu, checking the commands --------------------------


def run(
    eng: engine.Engine,
    unit: ecu.Ecu,
    seconds: float,
    *,
    ignition_on: bool = True,
    throttle_pct: float = 0.0,
    starter_on: bool = False,
    ac_request: bool = False,
) -> list[ecu.EcuOutputs]:
    trace = []
    for _ in range(round(seconds / DT)):
        s = eng.state
        v = engine.sensor_voltages(s)
        out = unit.step(
            DT,
            ecu.EcuInputs(
                ignition_on=ignition_on,
                air_temp_v=v["air_temp_v"],
                coolant_v=v["coolant_v"],
                map_v=v["map_v"],
                ckp_frequency_hz=engine.ckp_frequency_hz(s.rpm),
                throttle_pct=throttle_pct,
                lambda_v=engine.lambda_voltage(s.lambda_actual, sensor_ready=True),
                vss_frequency_hz=engine.vss_frequency_hz(s.vehicle_speed_kmh),
                ac_request=ac_request,
            ),
        )
        eng.step(DT, throttle_pct=throttle_pct, starter_on=starter_on, combustion=out.combustion)
        trace.append(out)
    return trace


def test_closed_loop_commands_crank_idle_run_keyoff() -> None:
    eng = engine.Engine(ambient_c=10.0, baro_kpa=100.0)
    unit = ecu.Ecu(ethanol_frac=1.0)

    key_on = run(eng, unit, 0.1)
    assert all(o.actuators.main_relay and not o.actuators.lambda_heater for o in key_on)

    crank = run(eng, unit, 1.0, starter_on=True)
    cranking = [o for o in crank if o.mode is M.CRANK]
    assert cranking
    assert all(o.actuators.cold_start for o in cranking)  # cold on hydrated ethanol
    assert all(not o.actuators.injection_sequential for o in cranking)
    assert all(not o.actuators.starter_inhibit for o in cranking)
    assert crank[-1].mode is M.IDLE

    idle = run(eng, unit, 3.0, ac_request=True)
    for o in idle:
        a = o.actuators
        assert a.injector_ms == (o.injection_ms,) * 4 and o.injection_ms > 0.0
        assert a.coil_advance_deg == (o.advance_deg,) * 2
        assert a.main_relay and a.starter_inhibit and a.lambda_heater
        assert a.fan_low and a.ac_compressor and not a.cold_start
        assert a.purge_pct == 0.0  # cold engine: open loop
        assert 0 <= a.iac_steps <= act.IAC_MAX_STEPS

    wot = run(eng, unit, 1.0, throttle_pct=100.0, ac_request=True)
    assert wot[-1].mode in (M.RUN, M.REV_LIMIT)
    assert not wot[-1].actuators.ac_compressor
    assert wot[-1].actuators.injection_sequential

    off = run(eng, unit, 3.0, ignition_on=False)
    by_pin = off[-1].actuators.by_pin()
    assert not any(by_pin.values()), by_pin
    assert off[-1].actuators.iac_steps == act.IAC_PARK_STEPS


def test_warm_idle_purges_in_closed_loop() -> None:
    eng = engine.Engine(ambient_c=25.0, baro_kpa=100.0)
    eng.state = dataclasses.replace(eng.state, coolant_c=engine.THERMOSTAT_C)
    unit = ecu.Ecu()
    run(eng, unit, 0.1)
    run(eng, unit, 1.0, starter_on=True)
    trace = run(eng, unit, 25.0)
    assert trace[0].actuators.purge_pct == 0.0
    assert trace[-1].actuators.purge_pct == act.PURGE_DUTY_PCT
