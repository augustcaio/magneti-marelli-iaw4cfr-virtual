import itertools
from collections.abc import Callable

import pytest

from iaw4cfr import sensors as s

# Source tables, Ciclo Diag vol. 13: temp degC -> (volts, ohms)
AIR_TABLE = {  # p. 191
    0: (3.97, 80000),
    10: (3.53, 50000),
    20: (3.04, 32000),
    30: (2.53, 21200),
    40: (2.05, 14300),
    50: (1.63, 10000),
    60: (1.27, 7100),
    70: (0.99, 5100),
    80: (0.77, 3800),
    90: (0.60, 2800),
    100: (0.47, 2200),
}
COOLANT_TABLE = {  # p. 192
    0: (4.15, 102000),
    10: (3.74, 61000),
    20: (3.25, 38000),
    30: (2.72, 25000),
    40: (2.21, 16000),
    50: (1.75, 11100),
    60: (1.36, 7800),
    70: (1.05, 5600),
    80: (0.81, 4000),
    90: (0.62, 3000),
    100: (0.48, 2200),
    110: (0.37, 1700),
    120: (0.29, 1300),
}
MAP_TABLE = {  # p. 193, kPa -> volts
    10: 0.422,
    20: 0.827,
    30: 1.232,
    35: 1.435,
    40: 1.637,
    50: 2.042,
    60: 2.447,
    70: 2.852,
    80: 3.257,
    90: 3.662,
    92: 3.743,
    100: 4.067,
    110: 4.472,
    120: 4.877,
    123: 4.999,
}

Fn = Callable[[float], float]
NTC = [
    (AIR_TABLE, s.air_temp_resistance, s.air_temp_voltage, s.air_temp_from_voltage),
    (COOLANT_TABLE, s.coolant_temp_resistance, s.coolant_temp_voltage, s.coolant_temp_from_voltage),
]
NTC_ROWS = [(t, row, r, v) for table, r, v, _ in NTC for t, row in table.items()]


@pytest.mark.parametrize(("temp_c", "row", "res_fn", "volt_fn"), NTC_ROWS)
def test_ntc_equations_match_table(
    temp_c: int, row: tuple[float, float], res_fn: Fn, volt_fn: Fn
) -> None:
    volts, ohms = row
    assert res_fn(temp_c) == pytest.approx(ohms, rel=s.NTC_RESISTANCE_TOLERANCE)
    assert volt_fn(temp_c) == pytest.approx(volts, rel=s.NTC_VOLTAGE_TOLERANCE)


@pytest.mark.parametrize(("volt_fn", "inv_fn", "rng"), [
    (s.air_temp_voltage, s.air_temp_from_voltage, s.AIR_TEMP_RANGE_C),
    (s.coolant_temp_voltage, s.coolant_temp_from_voltage, s.COOLANT_TEMP_RANGE_C),
])  # fmt: skip
def test_ntc_round_trip_and_monotonic(volt_fn: Fn, inv_fn: Fn, rng: tuple[float, float]) -> None:
    lo, hi = rng
    temps = [lo + (hi - lo) * i / 200 for i in range(201)]
    volts = [volt_fn(t) for t in temps]
    assert all(a > b for a, b in itertools.pairwise(volts))  # NTC: hotter = lower V
    for t, v in zip(temps, volts, strict=True):
        assert inv_fn(v) == pytest.approx(t, abs=1e-9)


@pytest.mark.parametrize(("kpa", "volts"), MAP_TABLE.items())
def test_map_equation_matches_table(kpa: float, volts: float) -> None:
    assert s.map_voltage(kpa) == pytest.approx(volts, rel=s.MAP_VOLTAGE_TOLERANCE)
    assert s.map_pressure_kpa(volts) == pytest.approx(kpa, rel=s.MAP_VOLTAGE_TOLERANCE)


def test_map_round_trip_and_monotonic() -> None:
    lo, hi = s.MAP_RANGE_KPA
    kpas = [lo + (hi - lo) * i / 200 for i in range(201)]
    volts = [s.map_voltage(p) for p in kpas]
    assert all(a < b for a, b in itertools.pairwise(volts))
    for p, v in zip(kpas, volts, strict=True):
        assert s.map_pressure_kpa(v) == pytest.approx(p, abs=1e-9)


@pytest.mark.parametrize(("fn", "bad"), [
    (s.air_temp_resistance, -0.1), (s.air_temp_voltage, 100.1),
    (s.air_temp_from_voltage, 4.5), (s.air_temp_from_voltage, 0.1),
    (s.coolant_temp_resistance, 120.1), (s.coolant_temp_voltage, -1.0),
    (s.coolant_temp_from_voltage, 5.0), (s.coolant_temp_from_voltage, 0.0),
    (s.map_voltage, 9.9), (s.map_voltage, 123.1),
    (s.map_pressure_kpa, 0.0), (s.map_pressure_kpa, 5.2),
])  # fmt: skip
def test_out_of_range_raises(fn: Fn, bad: float) -> None:
    with pytest.raises(ValueError):
        fn(bad)


def test_tps_table_is_transcribed() -> None:
    assert s.TPS_RESISTANCE_OHM[(60, 76)] == (3900.0, 1260.0)
    assert s.TPS_RESISTANCE_OHM[(60, 54)] == (3508.0, 3508.0)  # track end to end, fixed
    assert s.TPS_RESISTANCE_OHM[(54, 76)] == (1706.0, 4350.0)


@pytest.mark.parametrize(("volts", "bits", "vref", "counts"), [
    (0.0, 10, 5.0, 0), (5.0, 10, 5.0, 1023), (2.5, 10, 5.0, 512), (-1.0, 10, 5.0, 0),
    (9.0, 10, 5.0, 1023), (3.3, 12, 3.3, 4095), (1.0, 8, 5.0, 51),
])  # fmt: skip
def test_adc_counts(volts: float, bits: int, vref: float, counts: int) -> None:
    assert s.adc_counts(volts, bits=bits, vref=vref) == counts


@pytest.mark.parametrize(("bits", "vref"), [(0, 5.0), (10, 0.0)])
def test_adc_counts_bad_config(bits: int, vref: float) -> None:
    with pytest.raises(ValueError):
        s.adc_counts(1.0, bits=bits, vref=vref)
