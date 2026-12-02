"""On-board diagnostics: debounce, DTC memory, freeze frame, MIL and Ecu integration."""

import dataclasses

import pytest
from test_flex_closed_loop import DT, FLEX_SETTLE_S, FlexRig

from iaw4cfr import diagnostics as dg
from iaw4cfr import ecu, engine, sensors
from iaw4cfr import fuel_ignition as fi
from iaw4cfr import immobilizer as im
from iaw4cfr.ecu import EngineMode as M

KEY = im.Transponder(key_id=b"key-1", secret=b"s" * im.MIN_SECRET_BYTES)
CONFIRM_STEPS = round(dg.CIRCUIT_CONFIRM_S / DT)
MARGIN_STEPS = 5


def inputs(
    *, rpm: float = 850.0, coolant_c: float = 90.0, lambda_v: float = 0.45, **kw: object
) -> ecu.EcuInputs:
    good = ecu.EcuInputs(
        ignition_on=True,
        air_temp_v=sensors.air_temp_voltage(25.0),
        coolant_v=sensors.coolant_temp_voltage(coolant_c),
        map_v=sensors.map_voltage(35.0),
        ckp_frequency_hz=engine.ckp_frequency_hz(rpm),
        throttle_pct=0.0,
        lambda_v=lambda_v,
        vss_frequency_hz=0.0,
    )
    return dataclasses.replace(good, **kw)  # type: ignore[arg-type]  # test-only overrides


def run(e: ecu.Ecu, i: ecu.EcuInputs, steps: int) -> ecu.EcuOutputs:
    out = e.step(DT, i)
    for _ in range(steps - 1):
        out = e.step(DT, i)
    return out


CIRCUITS = [
    ("coolant_v", 0.0, dg.P0117, ecu.SENSOR_COOLANT, "coolant_c", ecu.LIMP_COOLANT_C),
    ("coolant_v", 5.0, dg.P0118, ecu.SENSOR_COOLANT, "coolant_c", ecu.LIMP_COOLANT_C),
    ("air_temp_v", 0.0, dg.P0112, ecu.SENSOR_AIR_TEMP, "air_temp_c", ecu.LIMP_AIR_TEMP_C),
    ("air_temp_v", 5.0, dg.P0113, ecu.SENSOR_AIR_TEMP, "air_temp_c", ecu.LIMP_AIR_TEMP_C),
    ("map_v", 0.0, dg.P0107, ecu.SENSOR_MAP, "map_kpa", ecu.LIMP_MAP_KPA),
    ("map_v", 5.0, dg.P0108, ecu.SENSOR_MAP, "map_kpa", ecu.LIMP_MAP_KPA),  # old gap
]


@pytest.mark.parametrize(("field", "volts", "code", "sensor", "attr", "limp"), CIRCUITS)
def test_circuit_fault_substitutes_now_and_confirms_after_t_confirm(
    field: str, volts: float, code: str, sensor: str, attr: str, limp: float
) -> None:
    e = ecu.Ecu()
    bad = inputs(**{field: volts})
    first = e.step(DT, bad)
    assert first.sensor_faults == {sensor}
    assert getattr(first, attr) == limp
    pending = run(e, bad, CONFIRM_STEPS - MARGIN_STEPS - 1)
    assert pending.dtcs_active == () and pending.dtcs_stored == () and not pending.mil_on
    confirmed = run(e, bad, 2 * MARGIN_STEPS)
    assert confirmed.dtcs_active == (code,)
    assert confirmed.dtcs_stored == (code,)
    assert confirmed.mil_on


@pytest.mark.parametrize(("field", "volts", "code", "sensor", "attr", "limp"), CIRCUITS)
def test_glitch_shorter_than_t_confirm_never_sets(
    field: str, volts: float, code: str, sensor: str, attr: str, limp: float
) -> None:
    e = ecu.Ecu()
    for _ in range(5):
        run(e, inputs(**{field: volts}), CONFIRM_STEPS - MARGIN_STEPS)
        out = run(e, inputs(), 1)
    assert out.dtcs_stored == () and out.sensor_faults == frozenset()


def test_map_open_circuit_regression() -> None:
    """5.0 V used to invert inside the MAP tolerance as ~123 kPa and was never flagged."""
    e = ecu.Ecu()
    out = run(e, inputs(map_v=5.0), CONFIRM_STEPS + MARGIN_STEPS)
    assert out.map_kpa == ecu.LIMP_MAP_KPA
    assert out.sensor_faults == {ecu.SENSOR_MAP}
    assert out.dtcs_active == (dg.P0108,)


def test_heal_keeps_history_and_clear_empties_both() -> None:
    e = ecu.Ecu()
    run(e, inputs(coolant_v=0.0), CONFIRM_STEPS + MARGIN_STEPS)
    still = run(e, inputs(), round(dg.HEAL_S / DT) - MARGIN_STEPS)
    assert still.dtcs_active == (dg.P0117,) and still.mil_on
    healed = run(e, inputs(), 2 * MARGIN_STEPS)
    assert healed.dtcs_active == ()
    assert healed.dtcs_stored == (dg.P0117,)
    assert not healed.mil_on
    assert e.freeze_frame(dg.P0117) is not None
    e.clear_dtcs()
    cleared = run(e, inputs(), 1)
    assert cleared.dtcs_active == () and cleared.dtcs_stored == () and not cleared.mil_on
    assert e.freeze_frame(dg.P0117) is None


def test_clear_while_fault_present_reconfirms() -> None:
    e = ecu.Ecu()
    run(e, inputs(map_v=0.0), CONFIRM_STEPS + MARGIN_STEPS)
    e.clear_dtcs()
    assert run(e, inputs(map_v=0.0), 1).dtcs_stored == ()
    assert run(e, inputs(map_v=0.0), CONFIRM_STEPS + MARGIN_STEPS).mil_on


def test_freeze_frame_holds_values_from_confirmation() -> None:
    e = ecu.Ecu()
    at_confirm = run(e, inputs(air_temp_v=5.0), CONFIRM_STEPS + MARGIN_STEPS)
    frame = e.freeze_frame(dg.P0113)
    assert frame is not None
    assert frame.rpm == pytest.approx(850.0)
    assert frame.coolant_c == pytest.approx(at_confirm.coolant_c)
    assert frame.map_kpa == pytest.approx(at_confirm.map_kpa)
    assert frame.air_temp_c == ecu.LIMP_AIR_TEMP_C  # the value the ECU was using
    assert frame.mode == M.IDLE.value
    assert dg.CIRCUIT_CONFIRM_S <= frame.time_s <= dg.CIRCUIT_CONFIRM_S + 2 * DT
    run(e, inputs(air_temp_v=5.0, rpm=3000.0, map_v=sensors.map_voltage(90.0)), 200)
    assert e.freeze_frame(dg.P0113) == frame
    assert e.freeze_frame(dg.P0118) is None


def test_untested_steps_freeze_timers_and_key_off_tests_nothing() -> None:
    e = ecu.Ecu()
    run(e, inputs(coolant_v=0.0), CONFIRM_STEPS - MARGIN_STEPS)
    off = run(e, inputs(coolant_v=0.0, ignition_on=False), 500)
    assert off.dtcs_stored == ()
    assert run(e, inputs(coolant_v=0.0), 2 * MARGIN_STEPS).dtcs_active == (dg.P0117,)


CLOSED_LOOP_STEPS = round(fi.LAMBDA_SENSOR_WARMUP_S / DT)


def test_p0134_stuck_lambda_only_in_closed_loop() -> None:
    warm = ecu.Ecu()
    run(warm, inputs(lambda_v=0.45), CLOSED_LOOP_STEPS)
    pending = run(warm, inputs(lambda_v=0.45), round(dg.LAMBDA_STUCK_S / DT) - MARGIN_STEPS)
    assert dg.P0134 not in pending.dtcs_stored
    assert dg.P0134 in run(warm, inputs(lambda_v=0.45), 2 * MARGIN_STEPS).dtcs_active
    cold = ecu.Ecu()  # open loop: below CLOSED_LOOP_COOLANT_C the sensor is not judged
    out = run(cold, inputs(lambda_v=0.45, coolant_c=30.0), CLOSED_LOOP_STEPS * 3)
    assert out.dtcs_stored == ()


@pytest.mark.parametrize(
    ("lambda_v", "trim", "code"), [(0.1, 1.25, dg.P0171), (0.8, 0.75, dg.P0172)]
)
def test_trim_pinned_at_clamp_sets_lean_rich(lambda_v: float, trim: float, code: str) -> None:
    e = ecu.Ecu()
    out = run(e, inputs(lambda_v=lambda_v), CLOSED_LOOP_STEPS)
    while out.fuel_trim != pytest.approx(trim):  # integral ramps to the clamp
        out = e.step(DT, inputs(lambda_v=lambda_v))
    pending = run(e, inputs(lambda_v=lambda_v), round(dg.TRIM_PINNED_S / DT) - MARGIN_STEPS)
    assert pending.fuel_trim == pytest.approx(trim)
    assert pending.dtcs_stored == ()
    out = run(e, inputs(lambda_v=lambda_v), 2 * MARGIN_STEPS)
    assert out.dtcs_active == (code,)


def test_flex_tank_switch_absorbed_by_learning_raises_nothing() -> None:
    for tank_from, tank_to in ((0.0, 1.0), (1.0, 0.0)):
        rig = FlexRig(tank_ethanol=tank_from, ecu_ethanol=tank_from)
        rig.warm()
        rig.start()
        rig.run(fi.LAMBDA_SENSOR_WARMUP_S + 5.0)
        rig.tank_ethanol = tank_to
        trace = rig.run(FLEX_SETTLE_S)
        if tank_to == 1.0:  # gasoline -> ethanol pins the trim lean for a while
            assert any(out.fuel_trim >= 1.0 + fi.TRIM_LIMIT for _, out in trace)
        assert trace[-1][1].ethanol_frac == pytest.approx(tank_to, abs=0.05)
        assert all(out.dtcs_stored == () for _, out in trace)


def test_healthy_closed_loop_drive_has_no_dtcs() -> None:
    rig = FlexRig(tank_ethanol=0.0)
    rig.warm()
    trace = rig.run(0.1)
    trace += rig.run(1.0, starter_on=True)
    trace += rig.run(fi.LAMBDA_SENSOR_WARMUP_S + 10.0)
    trace += rig.run(10.0, throttle_pct=20.0)
    trace += rig.run(10.0)
    outs = [out for _, out in trace]
    assert {M.CRANK, M.IDLE, M.RUN} <= {o.mode for o in outs}
    assert any(o.fuel_trim != 1.0 for o in outs if o.mode is M.RUN)  # closed loop in RUN
    off = run(rig.ecu, inputs(ignition_on=False, rpm=0.0), 100)
    assert off.mode is M.OFF
    for o in [*outs, off]:
        assert o.dtcs_active == () and o.dtcs_stored == () and not o.mil_on


def immo_ecu() -> tuple[ecu.Ecu, ecu.EcuOutputs]:
    e = ecu.Ecu(immobilizer=im.Immobilizer({KEY.key_id: KEY.secret}))
    return e, e.step(DT, inputs(rpm=0.0))


def test_p0513_on_denied_key_and_healed_by_good_key() -> None:
    e, first = immo_ecu()
    assert first.immo_challenge is not None
    out = run(e, inputs(rpm=0.0, immo_response=(KEY.key_id, b"\0" * 32)), 1)
    assert not out.immo_authorized
    assert out.dtcs_active == (dg.P0513,) and out.mil_on
    run(e, inputs(rpm=0.0, ignition_on=False), 1)
    challenge = run(e, inputs(rpm=0.0), 1).immo_challenge
    assert challenge is not None
    good = inputs(rpm=0.0, immo_response=(KEY.key_id, KEY.respond(challenge)))
    out = run(e, good, round(dg.HEAL_S / DT) + MARGIN_STEPS)
    assert out.immo_authorized
    assert out.dtcs_active == () and out.dtcs_stored == (dg.P0513,)


def test_p0513_never_without_immobilizer() -> None:
    e = ecu.Ecu(immobilizer=None)
    out = run(e, inputs(immo_response=(b"bogus", b"\0" * 32)), 200)
    assert out.immo_authorized
    assert dg.P0513 not in out.dtcs_stored


def test_debounce_unit_and_bad_input() -> None:
    d = dg.debounce(dg.Debounce(), failing=True, dt_s=0.6, confirm_s=1.0)
    assert not d.active
    d = dg.debounce(d, failing=True, dt_s=0.6, confirm_s=1.0)
    assert d.active
    d = dg.debounce(d, failing=False, dt_s=dg.HEAL_S, confirm_s=1.0)
    assert not d.active
    frame = dg.FreezeFrame(0.0, 0.0, 0.0, 0.0, "off", 0.0)
    with pytest.raises(ValueError, match="unknown DTC"):
        dg.Diagnostics().step(DT, {"P9999": True}, frame)
    with pytest.raises(ValueError, match="dt_s"):
        dg.Diagnostics().step(0.0, {}, frame)


BATTERY_STEPS = round(dg.BATTERY_CONFIRM_S / DT) + MARGIN_STEPS


def test_low_battery_sets_p0562_running_but_not_cranking() -> None:
    e = ecu.Ecu()
    out = run(e, inputs(rpm=200.0, battery_v=10.0), BATTERY_STEPS)
    assert out.mode is M.CRANK
    assert dg.P0562 not in out.dtcs_stored
    out = run(e, inputs(battery_v=10.0), BATTERY_STEPS)
    assert out.mode is M.IDLE
    assert out.battery_v == pytest.approx(10.0, abs=0.02)
    assert dg.P0562 in out.dtcs_active


def test_high_battery_sets_p0563() -> None:
    out = run(ecu.Ecu(), inputs(rpm=0.0, battery_v=16.0), BATTERY_STEPS)
    assert out.dtcs_active == (dg.P0563,)
