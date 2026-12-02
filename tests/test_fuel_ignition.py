import itertools

import pytest

from iaw4cfr import ecu
from iaw4cfr import fuel_ignition as fi
from iaw4cfr.ecu import EngineMode as M

RICH_V = 0.8
LEAN_V = 0.1


def test_interp1_clamps_and_interpolates() -> None:
    xs, ys = (0.0, 10.0, 20.0), (1.0, 3.0, 2.0)
    assert fi.interp1(xs, ys, -5.0) == 1.0
    assert fi.interp1(xs, ys, 25.0) == 2.0
    assert fi.interp1(xs, ys, 10.0) == 3.0
    assert fi.interp1(xs, ys, 5.0) == pytest.approx(2.0)
    assert fi.interp1(xs, ys, 15.0) == pytest.approx(2.5)


def test_interp2_bilinear_and_clamped() -> None:
    xs, ys = (0.0, 10.0), (0.0, 100.0)
    table = ((0.0, 10.0), (100.0, 110.0))
    assert fi.interp2(xs, ys, table, 5.0, 50.0) == pytest.approx(55.0)
    assert fi.interp2(xs, ys, table, -1.0, -1.0) == 0.0
    assert fi.interp2(xs, ys, table, 99.0, 999.0) == 110.0


def test_air_mass_ideal_gas_and_ve() -> None:
    # 100 kPa, 0 degC, VE 0.6: rho = 1.2754 kg/m3 x 249.75 cc
    assert fi.air_mass_mg(100.0, 0.0, 800.0) == pytest.approx(191.1, rel=1e-3)
    with pytest.raises(ValueError):
        fi.air_mass_mg(0.0, 25.0, 800.0)


def test_injection_grows_with_map_and_falls_with_air_temp() -> None:
    afr = fi.stoich_afr(0.0)
    by_map = [
        fi.injection_ms(fi.air_mass_mg(m, 25.0, 2000.0), afr, 1.0, 1.0) for m in (30, 60, 100)
    ]
    assert by_map == sorted(by_map) and len(set(by_map)) == 3
    by_temp = [fi.injection_ms(fi.air_mass_mg(60.0, t, 2000.0), afr, 1.0, 1.0) for t in (0, 40, 80)]
    assert by_temp == sorted(by_temp, reverse=True) and len(set(by_temp)) == 3


def test_injection_includes_dead_time_and_inverts() -> None:
    assert fi.injection_ms(0.0, 13.0, 1.0, 1.0) == fi.INJECTOR_DEAD_TIME_MS
    pulse = fi.injection_ms(60.0, 13.0, 1.0, 1.0)
    assert fi.injected_fuel_mg(pulse) == pytest.approx(60.0 / 13.0)
    assert fi.injected_fuel_mg(0.0) == 0.0


def test_ethanol_needs_more_fuel() -> None:
    def fuel(eth: float) -> float:
        return fi.injection_ms(100.0, fi.stoich_afr(eth), 1.0, 1.0) - fi.INJECTOR_DEAD_TIME_MS

    assert fuel(1.0) / fuel(0.0) == pytest.approx(13.0 / 9.0)
    assert fi.stoich_afr(0.5) == pytest.approx(11.0)
    with pytest.raises(ValueError):
        fi.stoich_afr(1.1)


def test_enrichment_cold_and_warm() -> None:
    assert fi.warmup_enrichment(0.0) > fi.warmup_enrichment(30.0) > 1.0
    assert fi.warmup_enrichment(fi.CLOSED_LOOP_COOLANT_C) == 1.0
    assert fi.warmup_enrichment(90.0) == 1.0
    assert fi.crank_enrichment(0.0) > fi.crank_enrichment(90.0) > 1.0


def test_advance_within_table_bounds() -> None:
    lo = min(min(row) for row in fi.ADV_DEG)
    hi = max(max(row) for row in fi.ADV_DEG)
    for rpm, map_kpa in itertools.product((0, 800, 1200, 3000, 7000), (10, 30, 45, 100, 120)):
        assert lo <= fi.advance_deg(rpm, map_kpa, 90.0) <= hi
        assert fi.advance_deg(rpm, map_kpa, 0.0) <= hi + max(fi.COLD_ADV_DEG)
    assert fi.advance_deg(850.0, 35.0, 0.0) > fi.advance_deg(850.0, 35.0, 90.0)


def test_pi_trim_direction_and_clamp() -> None:
    loop = fi.LambdaLoop()
    for _ in range(1000):
        loop = fi.lambda_loop_step(loop, lambda_v=LEAN_V, dt_s=0.01, active=True)
    assert loop.trim == 1.0 + fi.TRIM_LIMIT
    for _ in range(2000):
        loop = fi.lambda_loop_step(loop, lambda_v=RICH_V, dt_s=0.01, active=True)
    assert loop.trim == 1.0 - fi.TRIM_LIMIT
    assert fi.lambda_loop_step(loop, lambda_v=RICH_V, dt_s=0.01, active=False) == fi.LambdaLoop()


@pytest.mark.parametrize(
    ("mode", "coolant_c", "run_time_s", "expected"),
    [
        (M.IDLE, 90.0, 30.0, True),
        (M.RUN, 90.0, 30.0, True),
        (M.IDLE, 30.0, 30.0, False),  # cold
        (M.IDLE, 90.0, 5.0, False),  # sensor not warmed up
        (M.CRANK, 90.0, 30.0, False),
        (M.OVERRUN_CUT, 90.0, 30.0, False),
        (M.REV_LIMIT, 90.0, 30.0, False),
    ],
)
def test_closed_loop_conditions(
    mode: M, coolant_c: float, run_time_s: float, expected: bool
) -> None:
    assert ecu.closed_loop_active(mode, coolant_c=coolant_c, run_time_s=run_time_s) is expected


def test_flex_learning_direction_deadband_and_range() -> None:
    assert fi.learn_ethanol(0.5, 0.005, 1.0) == 0.5
    assert fi.learn_ethanol(0.5, 0.2, 1.0) > 0.5
    assert fi.learn_ethanol(0.5, -0.2, 1.0) < 0.5
    assert fi.learn_ethanol(1.0, 0.25, 100.0) == 1.0
    assert fi.learn_ethanol(0.0, -0.25, 100.0) == 0.0


def test_ecu_rejects_bad_initial_blend() -> None:
    with pytest.raises(ValueError):
        ecu.Ecu(ethanol_frac=-0.1)
