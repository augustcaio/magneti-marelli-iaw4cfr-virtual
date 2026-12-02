"""Engine <-> Ecu closed loop with real fueling: the tank's true blend sets lambda."""

import dataclasses
from collections import deque
from statistics import fmean

import pytest

from iaw4cfr import ecu, engine
from iaw4cfr import fuel_ignition as fi
from iaw4cfr.ecu import EngineMode as M

DT = 0.01
FLEX_SETTLE_S = 120.0  # bound on gasoline -> ethanol learning time
# The engine's lambda has no transport delay; without one the PI P-jump locks into a
# 2-step cycle that can sit off stoich. Port-to-sensor delay ~0.1 s is typical at idle.
EXHAUST_DELAY_STEPS = 10
LTFT_SETTLE_S = 120.0  # ~6 LTFT time constants


class FlexRig:
    def __init__(self, *, tank_ethanol: float, ecu_ethanol: float = 0.0) -> None:
        self.engine = engine.Engine(ambient_c=25.0, baro_kpa=100.0)
        self.ecu = ecu.Ecu(ethanol_frac=ecu_ethanol)
        self.tank_ethanol = tank_ethanol
        self.fuel_bias = 1.0  # injector delivers this x the commanded fuel
        self._refuel = False
        self.exhaust = deque([engine.LAMBDA_NO_COMBUSTION] * EXHAUST_DELAY_STEPS)

    def warm(self) -> None:
        """Hot restart: coolant already at thermostat temperature."""
        self.engine.state = dataclasses.replace(self.engine.state, coolant_c=engine.THERMOSTAT_C)

    def refuel(self, tank_ethanol: float) -> None:
        """Switch the tank and send the ECU its one-step refuel signal."""
        self.tank_ethanol = tank_ethanol
        self._refuel = True

    def lambda_actual(self, s: engine.EngineState, pulse_ms: float) -> float:
        fuel = fi.injected_fuel_mg(pulse_ms) * self.fuel_bias
        if fuel <= 0.0:
            return 1.0  # no fuel: engine ignores lambda_cmd when not firing
        air = fi.air_mass_mg(s.map_kpa, s.intake_air_c, s.rpm)
        return air / fuel / fi.stoich_afr(self.tank_ethanol)

    def run(
        self, seconds: float, *, throttle_pct: float = 0.0, starter_on: bool = False
    ) -> list[tuple[engine.EngineState, ecu.EcuOutputs]]:
        trace = []
        for _ in range(round(seconds / DT)):
            s = self.engine.state
            v = engine.sensor_voltages(s)
            self.exhaust.append(s.lambda_actual)
            lambda_at_sensor = self.exhaust.popleft()
            out = self.ecu.step(
                DT,
                ecu.EcuInputs(
                    ignition_on=True,
                    air_temp_v=v["air_temp_v"],
                    coolant_v=v["coolant_v"],
                    map_v=v["map_v"],
                    ckp_frequency_hz=engine.ckp_frequency_hz(s.rpm),
                    throttle_pct=throttle_pct,
                    lambda_v=engine.lambda_voltage(lambda_at_sensor, sensor_ready=True),
                    vss_frequency_hz=engine.vss_frequency_hz(s.vehicle_speed_kmh),
                    refuel=self._refuel,
                ),
            )
            self._refuel = False
            state = self.engine.step(
                DT,
                throttle_pct=throttle_pct,
                starter_on=starter_on,
                combustion=out.combustion,
                lambda_cmd=self.lambda_actual(s, out.injection_ms),
            )
            trace.append((state, out))
        return trace

    def start(self) -> None:
        self.run(0.1)
        self.run(1.0, starter_on=True)


def test_matching_blend_idle_oscillates_around_stoich() -> None:
    rig = FlexRig(tank_ethanol=0.0)
    rig.warm()
    rig.start()
    trace = rig.run(fi.LAMBDA_SENSOR_WARMUP_S + 10.0)[-500:]
    assert all(out.mode is M.IDLE for _, out in trace)
    lambdas = [s.lambda_actual for s, _ in trace]
    assert min(lambdas) < 1.0 < max(lambdas)
    assert fmean(lambdas) == pytest.approx(1.0, abs=0.015)
    assert all(abs(out.fuel_trim - 1.0) < 2 * fi.PI_P + fi.PI_KI_PER_S for _, out in trace)
    assert fmean(out.fuel_trim for _, out in trace) == pytest.approx(1.0, abs=0.02)
    assert trace[-1][1].ethanol_frac < 0.05


def test_tank_switch_to_ethanol_is_learned() -> None:
    rig = FlexRig(tank_ethanol=0.0)
    rig.warm()
    rig.start()
    rig.run(fi.LAMBDA_SENSOR_WARMUP_S + 5.0)
    rig.refuel(1.0)
    trace = rig.run(FLEX_SETTLE_S)
    settled = next(i * DT for i, (_, out) in enumerate(trace) if out.ethanol_frac >= 0.95)
    assert settled < FLEX_SETTLE_S
    tail = trace[-500:]
    assert tail[-1][1].ethanol_frac == pytest.approx(1.0, abs=0.05)
    assert fmean(out.fuel_trim for _, out in tail) == pytest.approx(1.0, abs=0.03)
    assert fmean(s.lambda_actual for s, _ in tail) == pytest.approx(1.0, abs=0.015)


def test_cold_start_runs_open_loop_and_rich() -> None:
    rig = FlexRig(tank_ethanol=0.0)
    rig.start()
    trace = rig.run(5.0)
    assert all(out.fuel_trim == 1.0 for _, out in trace)
    assert all(out.lambda_target < 1.0 for _, out in trace)
    assert trace[-1][1].mode is M.IDLE


def test_no_combustion_means_no_injection() -> None:
    rig = FlexRig(tank_ethanol=0.0)
    rig.warm()
    rig.start()
    rig.run(3.0)
    blip = rig.run(1.0, throttle_pct=30.0)
    decel = rig.run(3.0)
    key_on = FlexRig(tank_ethanol=0.0).run(0.5)
    for _, out in [*key_on, *blip, *decel]:
        assert (out.injection_ms > 0.0) is out.combustion
    cut = [out for _, out in decel if out.mode is M.OVERRUN_CUT]
    assert cut
    assert all(out.injection_ms == 0.0 and out.fuel_trim == 1.0 for out in cut)


def close_flex_window(rig: FlexRig) -> None:
    rig.warm()
    rig.start()
    rig.run(fi.LAMBDA_SENSOR_WARMUP_S + fi.FLEX_WINDOW_S + 1.0)
    assert rig.ecu.flex_window_s <= 0.0


def test_injector_bias_is_absorbed_by_ltft_not_ethanol() -> None:
    rig = FlexRig(tank_ethanol=0.5, ecu_ethanol=0.5)  # mid blend: ethanol could move both ways
    close_flex_window(rig)
    before = rig.ecu.ethanol_frac
    rig.fuel_bias = 1.08  # +8 % fuel, e.g. a worn injector
    trace = rig.run(LTFT_SETTLE_S)
    tail = trace[-500:]
    # abs=0.015: the narrowband limit cycle lets the LTFT wander ~1.5 % even with no bias.
    assert fmean(out.long_term_trim for _, out in tail) == pytest.approx(1 / 1.08, abs=0.015)
    assert abs(tail[-1][1].ethanol_frac - before) < 0.03
    assert fmean(out.fuel_trim for _, out in tail) == pytest.approx(1.0, abs=0.02)
    assert fmean(s.lambda_actual for s, _ in tail) == pytest.approx(1.0, abs=0.015)
    assert all(out.dtcs_stored == () for _, out in trace)


def test_refuel_reopens_ethanol_learning_and_ltft_holds() -> None:
    rig = FlexRig(tank_ethanol=0.0)
    close_flex_window(rig)
    rig.refuel(1.0)
    trace = rig.run(FLEX_SETTLE_S)
    tail = trace[-500:]
    assert tail[-1][1].ethanol_frac == pytest.approx(1.0, abs=0.05)
    assert all(out.long_term_trim == pytest.approx(1.0, abs=0.02) for _, out in trace)
    assert fmean(s.lambda_actual for s, _ in tail) == pytest.approx(1.0, abs=0.015)


def test_tank_switch_without_refuel_goes_to_ltft_only() -> None:
    rig = FlexRig(tank_ethanol=0.0)
    close_flex_window(rig)
    rig.tank_ethanol = 1.0  # no refuel signal: the ECU cannot know the blend changed
    trace = rig.run(10.0)
    assert all(out.ethanol_frac == trace[0][1].ethanol_frac for _, out in trace)
    assert trace[-1][1].long_term_trim > 1.05
