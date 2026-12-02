import dataclasses
from collections.abc import Callable

import pytest

from iaw4cfr import ecu, engine, sensors
from iaw4cfr.ecu import EngineMode as M

DT = 0.01


def inputs(
    *, ignition_on: bool = True, rpm: float = 0.0, throttle_pct: float = 0.0
) -> ecu.EcuInputs:
    return ecu.EcuInputs(
        ignition_on=ignition_on,
        air_temp_v=sensors.air_temp_voltage(25.0),
        coolant_v=sensors.coolant_temp_voltage(90.0),
        map_v=sensors.map_voltage(35.0),
        ckp_frequency_hz=engine.ckp_frequency_hz(rpm),
        throttle_pct=throttle_pct,
        lambda_v=0.45,
        vss_frequency_hz=0.0,
    )


@pytest.mark.parametrize(
    ("prev", "rpm", "throttle", "expected"),
    [
        (M.OFF, 0.0, 0.0, M.STOPPED),
        (M.STOPPED, 200.0, 0.0, M.CRANK),
        # crank exit 400 vs stall 300
        (M.CRANK, 399.0, 0.0, M.CRANK),
        (M.CRANK, 400.0, 0.0, M.IDLE),
        (M.IDLE, 301.0, 0.0, M.IDLE),
        (M.IDLE, 299.0, 0.0, M.CRANK),
        (M.IDLE, 0.0, 0.0, M.STOPPED),
        # idle <-> run on throttle
        (M.IDLE, 850.0, 1.0, M.IDLE),
        (M.IDLE, 850.0, 1.1, M.RUN),
        (M.RUN, 1400.0, 0.0, M.IDLE),
        # overrun cut 1500 vs resume 1200
        (M.RUN, 1500.0, 0.0, M.IDLE),
        (M.RUN, 1501.0, 0.0, M.OVERRUN_CUT),
        (M.RUN, 3000.0, 5.0, M.RUN),
        (M.OVERRUN_CUT, 1201.0, 0.0, M.OVERRUN_CUT),
        (M.OVERRUN_CUT, 1199.0, 0.0, M.IDLE),
        (M.OVERRUN_CUT, 1400.0, 5.0, M.RUN),
        # rev limit 6400 vs resume 6200
        (M.RUN, 6399.0, 100.0, M.RUN),
        (M.RUN, 6400.0, 100.0, M.REV_LIMIT),
        (M.REV_LIMIT, 6201.0, 100.0, M.REV_LIMIT),
        (M.REV_LIMIT, 6199.0, 100.0, M.RUN),
        (M.REV_LIMIT, 6199.0, 0.0, M.OVERRUN_CUT),
    ],
)
def test_mode_transitions(prev: M, rpm: float, throttle: float, expected: M) -> None:
    assert ecu.next_mode(prev, ignition_on=True, rpm=rpm, throttle_pct=throttle) is expected


@pytest.mark.parametrize("prev", list(M))
def test_key_off_is_off_from_any_mode(prev: M) -> None:
    assert ecu.next_mode(prev, ignition_on=False, rpm=3000.0, throttle_pct=50.0) is M.OFF


def test_combustion_only_in_crank_idle_run() -> None:
    granted = {M.CRANK, M.IDLE, M.RUN}
    cases = {
        M.OFF: inputs(ignition_on=False),
        M.STOPPED: inputs(),
        M.CRANK: inputs(rpm=200.0),
        M.IDLE: inputs(rpm=850.0),
        M.RUN: inputs(rpm=3000.0, throttle_pct=30.0),
        M.OVERRUN_CUT: inputs(rpm=3000.0),
        M.REV_LIMIT: inputs(rpm=6500.0, throttle_pct=100.0),
    }
    for mode, inp in cases.items():
        e = ecu.Ecu()
        e.mode = M.RUN if mode not in (M.OFF, M.STOPPED, M.CRANK) else M.OFF
        out = e.step(DT, inp)
        assert out.mode is mode
        assert out.combustion is (mode in granted)


def test_rpm_and_conversion_in_range() -> None:
    out = ecu.Ecu().step(DT, inputs(rpm=850.0))
    assert out.rpm == pytest.approx(850.0)
    assert out.coolant_c == pytest.approx(90.0, abs=0.5)
    assert out.air_temp_c == pytest.approx(25.0, abs=0.5)
    assert out.map_kpa == pytest.approx(35.0, abs=0.2)
    assert out.sensor_faults == frozenset()


@pytest.mark.parametrize(
    ("break_", "sensor", "attr", "limp"),
    [
        (
            lambda i: dataclasses.replace(i, coolant_v=4.99),
            ecu.SENSOR_COOLANT,
            "coolant_c",
            ecu.LIMP_COOLANT_C,
        ),
        (
            lambda i: dataclasses.replace(i, coolant_v=0.0),
            ecu.SENSOR_COOLANT,
            "coolant_c",
            ecu.LIMP_COOLANT_C,
        ),
        (
            lambda i: dataclasses.replace(i, air_temp_v=4.99),
            ecu.SENSOR_AIR_TEMP,
            "air_temp_c",
            ecu.LIMP_AIR_TEMP_C,
        ),
        (
            lambda i: dataclasses.replace(i, air_temp_v=0.0),
            ecu.SENSOR_AIR_TEMP,
            "air_temp_c",
            ecu.LIMP_AIR_TEMP_C,
        ),
        # MAP high side tolerance reaches past 5 V, so only a short to ground is detectable.
        (lambda i: dataclasses.replace(i, map_v=0.0), ecu.SENSOR_MAP, "map_kpa", ecu.LIMP_MAP_KPA),
    ],
)
def test_fault_substitution_and_recovery(
    break_: Callable[[ecu.EcuInputs], ecu.EcuInputs], sensor: str, attr: str, limp: float
) -> None:
    e = ecu.Ecu()
    good = inputs(rpm=850.0)
    bad = e.step(DT, break_(good))
    assert bad.sensor_faults == {sensor}
    assert getattr(bad, attr) == limp
    assert bad.mode is M.IDLE  # a sensor fault alone does not withdraw combustion
    recovered = e.step(DT, good)
    assert recovered.sensor_faults == frozenset()
    assert getattr(recovered, attr) != limp


def test_adc_round_trip_within_one_lsb() -> None:
    for i in range(501):
        v = i * 0.01
        assert abs(ecu.quantize(v) - v) <= ecu.ADC_LSB_V


def test_adc_saturates() -> None:
    assert ecu.quantize(7.0) == pytest.approx(ecu.ADC_VREF_V)
    assert ecu.quantize(-1.0) == 0.0


@pytest.mark.parametrize("dt", [0.0, -0.01, float("nan")])
def test_invalid_dt_raises(dt: float) -> None:
    with pytest.raises(ValueError, match="dt_s"):
        ecu.Ecu().step(dt, inputs())
