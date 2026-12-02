import dataclasses
import itertools
from typing import Any

import pytest

from iaw4cfr import engine as e

DT = 0.01


def run(
    eng: e.Engine,
    seconds: float,
    *,
    throttle_pct: float,
    starter_on: bool,
    combustion: bool,
    lambda_cmd: float = 1.0,
) -> list[e.EngineState]:
    return [
        eng.step(
            DT,
            throttle_pct=throttle_pct,
            starter_on=starter_on,
            combustion=combustion,
            lambda_cmd=lambda_cmd,
        )
        for _ in range(round(seconds / DT))
    ]


def started_engine(ambient_c: float = 25.0) -> e.Engine:
    eng = e.Engine(ambient_c=ambient_c, baro_kpa=100.0)
    run(eng, 1.0, throttle_pct=0.0, starter_on=True, combustion=True)
    return eng


def test_cold_start_reaches_and_holds_idle() -> None:
    eng = started_engine()
    states = run(eng, 5.0, throttle_pct=0.0, starter_on=False, combustion=True)
    assert states[-1].rpm == pytest.approx(e.IDLE_RPM, rel=0.01)
    assert all(abs(s.rpm - e.IDLE_RPM) < 10.0 for s in states[300:])


def test_cutting_combustion_stalls_to_zero() -> None:
    eng = started_engine()
    states = run(eng, 3.0, throttle_pct=0.0, starter_on=False, combustion=False)
    assert states[-1].rpm == 0.0
    assert states[-1].lambda_actual == e.LAMBDA_NO_COMBUSTION


def test_starter_without_combustion_never_exceeds_cranking() -> None:
    eng = e.Engine(ambient_c=25.0, baro_kpa=100.0)
    states = run(eng, 5.0, throttle_pct=100.0, starter_on=True, combustion=False)
    assert max(s.rpm for s in states) <= e.CRANK_RPM
    assert states[-1].rpm == pytest.approx(e.CRANK_RPM, rel=0.01)


def test_map_rises_with_throttle_and_stays_in_range() -> None:
    eng = started_engine()
    finals = []
    for throttle in (0.0, 25.0, 50.0, 100.0):
        states = run(eng, 2.0, throttle_pct=throttle, starter_on=False, combustion=True)
        assert all(10.0 <= s.map_kpa <= eng.baro_kpa for s in states)
        finals.append(states[-1].map_kpa)
    assert finals == sorted(finals)
    assert finals[0] == pytest.approx(e.MAP_IDLE_KPA, abs=1.0)
    assert finals[-1] == pytest.approx(eng.baro_kpa, abs=1.0)


def test_coolant_without_fan_heat_soaks_past_thermostat_at_idle() -> None:
    eng = started_engine(ambient_c=20.0)
    temps = [
        s.coolant_c for s in run(eng, 3000.0, throttle_pct=0.0, starter_on=False, combustion=True)
    ]
    assert all(b >= a for a, b in itertools.pairwise(temps))
    assert max(temps) > 100.0
    assert temps[-1] == pytest.approx(e.HEAT_SOAK_C, abs=0.5)


def hot_engine() -> e.Engine:
    eng = started_engine()
    eng.state = dataclasses.replace(eng.state, coolant_c=102.0)
    return eng


@pytest.mark.parametrize(
    "kw", [{"fan_on": True}, {"vehicle_speed_kmh": e.RAM_AIR_KMH}], ids=["fan", "ram_air"]
)
def test_fan_or_ram_air_cools_hot_coolant(kw: dict[str, Any]) -> None:
    eng = hot_engine()
    temps = [
        eng.step(DT, throttle_pct=0.0, starter_on=False, combustion=True, **kw).coolant_c
        for _ in range(round(120.0 / DT))
    ]
    assert all(b <= a for a, b in itertools.pairwise(temps))
    assert temps[-1] < 95.0


def test_hot_coolant_climbs_at_idle_without_fan() -> None:
    eng = hot_engine()
    run(eng, 30.0, throttle_pct=0.0, starter_on=False, combustion=True)
    assert eng.state.coolant_c > 102.0


def test_ckp_each_tooth_once_per_rev_with_gap() -> None:
    step = 0.1
    seq = [e.ckp_tooth(i * step) for i in range(round(360.0 / step))]
    teeth = [t for i, t in enumerate(seq) if t is not None and (i == 0 or seq[i - 1] != t)]
    assert teeth == list(range(e.CKP_TEETH - e.CKP_MISSING))
    assert seq.count(None) * step == pytest.approx(e.CKP_MISSING * e.CKP_PITCH_DEG)
    assert e.ckp_tooth(360.0 + 5.0) == e.ckp_tooth(5.0) == 0  # second crank rev of the cycle


def test_ckp_frequency() -> None:
    assert e.ckp_frequency_hz(600.0) == pytest.approx(10.0 * e.CKP_TEETH)


def test_lambda_voltage() -> None:
    assert e.lambda_voltage(0.9, sensor_ready=True) > 0.6
    assert e.lambda_voltage(1.1, sensor_ready=True) < 0.3
    assert e.lambda_voltage(e.LAMBDA_NO_COMBUSTION, sensor_ready=True) < 0.3
    assert e.lambda_voltage(0.9, sensor_ready=False) == 0.45


def test_knock_and_vss() -> None:
    quiet = e.knock_amplitude_v(3000.0, knocking=False)
    assert 0.0 < quiet < e.knock_amplitude_v(3000.0, knocking=True)
    assert e.knock_amplitude_v(0.0, knocking=True) == 0.0
    assert e.vss_frequency_hz(36.0) == pytest.approx(36.0 / 3600.0 * e.VSS_PULSES_PER_KM)


@pytest.mark.parametrize("ambient_c", [-10.0, 50.0])
def test_sensor_voltages_never_raise(ambient_c: float) -> None:
    eng = e.Engine(ambient_c=ambient_c, baro_kpa=100.0)
    states = [eng.state]
    states += run(eng, 1.0, throttle_pct=0.0, starter_on=True, combustion=True)
    states += run(eng, 2.0, throttle_pct=100.0, starter_on=False, combustion=True)
    for s in states:
        assert set(e.sensor_voltages(s)) == {"air_temp_v", "coolant_v", "map_v"}


def test_deterministic() -> None:
    def trace() -> list[e.EngineState]:
        eng = e.Engine(ambient_c=15.0, baro_kpa=95.0)
        out = run(eng, 1.0, throttle_pct=0.0, starter_on=True, combustion=True)
        out += run(eng, 1.0, throttle_pct=40.0, starter_on=False, combustion=True, lambda_cmd=0.9)
        return out

    assert trace() == trace()


@pytest.mark.parametrize(("dt_s", "throttle"), [(0.0, 0.0), (-0.1, 0.0), (DT, -1.0), (DT, 100.1)])
def test_invalid_inputs_raise(dt_s: float, throttle: float) -> None:
    eng = e.Engine(ambient_c=25.0, baro_kpa=100.0)
    with pytest.raises(ValueError):
        eng.step(dt_s, throttle_pct=throttle, starter_on=False, combustion=False)


def test_battery_rests_sags_cranking_and_charges_running() -> None:
    eng = e.Engine(ambient_c=25.0, baro_kpa=100.0)
    assert eng.state.battery_v == e.BATTERY_REST_V
    crank = run(eng, 1.0, throttle_pct=0.0, starter_on=True, combustion=False)
    assert crank[-1].battery_v == pytest.approx(e.BATTERY_CRANK_V, abs=0.05)
    idle = run(eng, 3.0, throttle_pct=0.0, starter_on=False, combustion=True)
    assert idle[-1].battery_v == pytest.approx(e.ALTERNATOR_V, abs=0.05)
    off = run(eng, 5.0, throttle_pct=0.0, starter_on=False, combustion=False)
    assert off[-1].rpm == 0.0
    assert off[-1].battery_v == pytest.approx(e.BATTERY_REST_V, abs=0.05)


def test_idle_follows_iac_and_drops_with_ac_load() -> None:
    def idle(**kw: Any) -> float:
        eng = started_engine()
        for _ in range(round(3.0 / DT)):
            s = eng.step(DT, throttle_pct=0.0, starter_on=False, combustion=True, **kw)
        return s.rpm

    base = idle()
    assert base == pytest.approx(e.IDLE_RPM, rel=0.01)
    assert idle(iac_steps=e.IAC_BASE_STEPS + 25.0) == pytest.approx(base + 100.0, abs=5.0)
    assert idle(ac_load=True) == pytest.approx(base - e.AC_LOAD_RPM, abs=5.0)
    with pytest.raises(ValueError, match="iac_steps"):
        e.Engine(ambient_c=25.0, baro_kpa=100.0).step(
            DT, throttle_pct=0.0, starter_on=False, combustion=True, iac_steps=-1.0
        )
