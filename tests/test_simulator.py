"""Scenario-level checks of the engine <-> ECU rig."""

import itertools

import pytest

from iaw4cfr import actuators as act
from iaw4cfr import ecu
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
