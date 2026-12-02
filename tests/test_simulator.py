"""Scenario-level checks of the engine <-> ECU rig."""

import itertools

import pytest

from iaw4cfr import actuators as act
from iaw4cfr import ecu
from iaw4cfr import simulator as sim
from iaw4cfr.diagnostics import P0108, P0118, P0513
from iaw4cfr.ecu import EngineMode as M
from iaw4cfr.simulator import DT_S, SCENARIOS, Fault, Phase, Snapshot, Vehicle, run


def play(name: str, seed: int = 0) -> tuple[Vehicle, list[Snapshot]]:
    sc = SCENARIOS[name]
    v = sc.vehicle(seed=seed)
    return v, list(run(v, sc.phases))


def test_partida_reaches_idle() -> None:
    _, trace = play("partida")
    assert any(s.ecu.mode is M.CRANK for s in trace)
    assert all(s.ecu.mode is M.IDLE for s in trace[-500:])


def test_flex_learns_ethanol() -> None:
    _, trace = play("flex")
    assert trace[0].ecu.ethanol_frac == 0.0
    assert trace[-1].ecu.ethanol_frac >= 0.9


def test_falha_sensor_sets_p0108_mil_and_freeze_frame() -> None:
    v, trace = play("falha-sensor")
    last = trace[-1].ecu
    assert P0108 in last.dtcs_active
    assert last.mil_on
    frame = v.ecu.freeze_frame(P0108)
    assert frame is not None
    assert frame.mode == M.IDLE.value


def test_chave_invalida_never_starts_and_locks_out() -> None:
    v, trace = play("chave-invalida")
    assert not any(s.ecu.combustion for s in trace)
    assert all(s.engine.rpm == 0.0 for s in trace)
    assert P0513 in trace[-1].ecu.dtcs_stored
    assert v.ecu.immobilizer is not None and v.ecu.immobilizer.locked_out


def test_valid_key_starts() -> None:
    v = Vehicle(immobilizer=True, valid_key=True)
    v.warm()
    v.key_on = True
    list(run(v, SCENARIOS["partida"].phases, duration_s=5.0))
    assert v.ecu.mode is M.IDLE
    assert P0513 not in v.ecu.diagnostics.stored


def test_aceleracao_hits_rev_limit_and_ends_off() -> None:
    _, trace = play("aceleracao")
    modes = {s.ecu.mode for s in trace}
    assert {M.RUN, M.OVERRUN_CUT, M.REV_LIMIT} <= modes
    assert trace[-1].ecu.mode is M.OFF
    assert trace[-1].engine.rpm == 0.0


def test_aquecimento_thermal_fan_cycles_without_ac() -> None:
    v, trace = play("aquecimento")
    assert not v.ac_on and not any(s.ecu.actuators.ac_compressor for s in trace)
    fan = [s.ecu.actuators.fan_low for s in trace]
    on = fan.index(True)
    assert trace[on].ecu.coolant_c >= act.FAN_LOW_ON_C
    off = fan.index(False, on)
    assert trace[off].ecu.coolant_c <= act.FAN_LOW_OFF_C
    assert max(s.engine.coolant_c for s in trace) < act.FAN_HIGH_ON_C


def test_warm_idle_fan_holds_coolant_in_hysteresis_band() -> None:
    v = Vehicle()
    v.warm()
    trace = list(run(v, (Phase(0.5), Phase(1.5, starter=True), Phase(400.0))))
    fan = [s.ecu.actuators.fan_low for s in trace]
    toggles = sum(a != b for a, b in itertools.pairwise(fan))
    assert toggles >= 4  # at least two full on/off cycles
    temps = [s.engine.coolant_c for s in trace[round(60.0 / DT_S) :]]
    assert min(temps) >= act.FAN_LOW_OFF_C - 1.0
    assert max(temps) <= act.FAN_LOW_ON_C + 1.0


@pytest.mark.parametrize("name", ["partida", "aceleracao"])
def test_healthy_run_has_no_dtcs_and_charges(name: str) -> None:
    _, trace = play(name)
    assert all(s.ecu.dtcs_stored == () for s in trace)
    idle = [s.ecu.battery_v for s in trace if s.ecu.mode is M.IDLE]
    assert idle[-1] == pytest.approx(14.1, abs=0.1)
    assert min(s.ecu.battery_v for s in trace if s.ecu.mode is M.CRANK) < 11.5  # sags


def ac_idle_trace() -> list[Snapshot]:
    v = Vehicle()
    v.warm()
    start = (Phase(0.5), Phase(1.5, starter=True))
    return list(run(v, (*start, Phase(30.0), Phase(40.0, ac_on=True), Phase(1.0, key_on=False))))


def test_idle_settles_on_target_with_and_without_ac() -> None:
    trace = ac_idle_trace()
    no_ac, ac = trace[round(32.0 / DT_S) - 1].ecu, trace[round(72.0 / DT_S) - 1].ecu
    assert not no_ac.actuators.ac_compressor
    assert no_ac.rpm == pytest.approx(act.IDLE_TARGET_RPM, abs=10.0)
    assert ac.actuators.ac_compressor
    assert ac.rpm == pytest.approx(act.IDLE_TARGET_AC_RPM, abs=10.0)


def test_ac_engage_dips_idle_then_recovers_without_stall() -> None:
    engaged = [s.ecu for s in ac_idle_trace()[round(32.0 / DT_S) : round(72.0 / DT_S)]]
    assert all(o.mode is M.IDLE for o in engaged)
    assert min(o.rpm for o in engaged) < act.IDLE_TARGET_RPM - 30.0  # compressor load
    assert min(o.rpm for o in engaged) > ecu.STALL_RPM
    assert engaged[-1].rpm > act.IDLE_TARGET_RPM


def test_key_off_parks_iac() -> None:
    last = ac_idle_trace()[-1].ecu.actuators
    assert last.iac_steps == act.IAC_PARK_STEPS
    assert last.iac_phase == act.IAC_OFF


def test_same_seed_same_output() -> None:
    assert play("chave-invalida", seed=7)[1] == play("chave-invalida", seed=7)[1]
    assert play("aceleracao")[1] == play("aceleracao")[1]


def test_duration_override_cuts_and_extends() -> None:
    sc = SCENARIOS["partida"]
    assert len(list(run(sc.vehicle(), sc.phases, duration_s=1.0))) == 100
    assert len(list(run(sc.vehicle(), sc.phases, duration_s=40.0))) == 4000


@pytest.mark.parametrize("fault", list(Fault))
def test_fault_overrides_sensor_volts(fault: Fault) -> None:
    v = Vehicle()
    v.key_on = True
    v.inject_fault(ecu.SENSOR_COOLANT, fault)
    out = [v.step() for _ in range(150)][-1].ecu
    assert ecu.SENSOR_COOLANT in out.sensor_faults
    v.clear_fault()
    assert ecu.SENSOR_COOLANT not in v.step().ecu.sensor_faults


def test_fault_is_scoped_to_its_phase() -> None:
    v = Vehicle()
    v.warm()
    phases = (
        Phase(0.5),
        Phase(1.5, starter=True),
        Phase(3.0, fault=(ecu.SENSOR_COOLANT, Fault.OPEN)),
        Phase(5.0),
    )
    trace = list(run(v, phases))
    assert P0118 in trace[round(5.0 / DT_S) - 1].ecu.dtcs_active
    assert v.fault is None
    assert P0118 not in trace[-1].ecu.dtcs_active
    assert P0118 in trace[-1].ecu.dtcs_stored


def test_unknown_sensor_rejected() -> None:
    with pytest.raises(ValueError, match="sensor"):
        Vehicle().inject_fault("oil", Fault.OPEN)


def test_postcat_sensor_warm_idle_is_steady_and_rich_of_switch() -> None:
    v = Vehicle()
    v.warm()
    trace = list(run(v, (Phase(0.5), Phase(1.5, starter=True), Phase(20.0))))
    tail = [s.lambda2_v for s in trace[-500:]]
    assert all(0.6 <= x <= 0.7 for x in tail)
    assert max(tail) - min(tail) < 0.02  # small ripple: the cat damps sensor 1 switching
    s1 = [s.lambda_v for s in trace[-500:]]
    assert max(s1) - min(s1) > 0.5  # while sensor 1 keeps switching rich/lean


def test_postcat_sensor_low_when_cold_or_off() -> None:
    _, trace = play("partida")  # cold start: cat below light-off the whole run
    assert all(s.lambda2_v < 0.1 for s in trace)
    v = Vehicle()
    v.warm()
    hot = list(run(v, (Phase(0.5), Phase(1.5, starter=True), Phase(10.0), Phase(15.0, False))))
    assert hot[-1].lambda2_v < 0.1  # key off: no exhaust gas, decays to lean


def test_postcat_lag_is_first_order() -> None:
    v = Vehicle()
    v.warm()
    trace = list(run(v, (Phase(0.5), Phase(1.5, starter=True), Phase(3.0))))
    # From combustion onset, ~63 % of the step after one time constant (exhaust delay aside).
    firing = next(i for i, s in enumerate(trace) if s.lambda_v > 0.1)
    after_tau = trace[firing + round(sim.POSTCAT_TAU_S / DT_S)].lambda2_v
    assert 0.55 * sim.POSTCAT_V < after_tau < 0.75 * sim.POSTCAT_V
