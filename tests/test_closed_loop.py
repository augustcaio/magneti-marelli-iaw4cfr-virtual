"""Engine <-> Ecu closed loop: the ECU's combustion permission drives the engine model."""

import pytest

from iaw4cfr import ecu, engine
from iaw4cfr.ecu import EngineMode as M

DT = 0.01


class Rig:
    def __init__(self) -> None:
        self.engine = engine.Engine(ambient_c=25.0, baro_kpa=100.0)
        self.ecu = ecu.Ecu()

    def run(
        self,
        seconds: float,
        *,
        ignition_on: bool = True,
        throttle_pct: float = 0.0,
        starter_on: bool = False,
    ) -> list[tuple[engine.EngineState, ecu.EcuOutputs]]:
        trace = []
        for _ in range(round(seconds / DT)):
            s = self.engine.state
            v = engine.sensor_voltages(s)
            out = self.ecu.step(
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
                ),
            )
            state = self.engine.step(
                DT, throttle_pct=throttle_pct, starter_on=starter_on, combustion=out.combustion
            )
            trace.append((state, out))
        return trace


def idling_rig() -> Rig:
    rig = Rig()
    rig.run(0.1)
    rig.run(1.0, starter_on=True)
    rig.run(3.0)
    return rig


def test_key_on_is_stopped() -> None:
    trace = Rig().run(0.1)
    assert trace[-1][1].mode is M.STOPPED
    assert not trace[-1][1].combustion
    assert trace[-1][0].rpm == 0.0


def test_crank_reaches_and_holds_idle() -> None:
    rig = Rig()
    rig.run(0.1)
    crank = rig.run(1.0, starter_on=True)
    modes = [out.mode for _, out in crank]
    assert M.CRANK in modes
    assert modes[-1] is M.IDLE
    hold = rig.run(5.0)
    assert all(out.mode is M.IDLE for _, out in hold)
    assert hold[-1][0].rpm == pytest.approx(engine.IDLE_RPM, rel=0.01)
    assert hold[-1][1].sensor_faults == frozenset()


def test_blip_overrun_cut_then_idle_without_stall() -> None:
    rig = idling_rig()
    blip = rig.run(1.0, throttle_pct=30.0)
    assert blip[-1][1].mode is M.RUN
    assert blip[-1][0].rpm > ecu.OVERRUN_CUT_RPM
    decel = rig.run(3.0)
    modes = [out.mode for _, out in decel]
    assert modes[0] is M.OVERRUN_CUT
    assert modes[-1] is M.IDLE
    assert min(s.rpm for s, _ in decel) > ecu.STALL_RPM
    assert decel[-1][0].rpm == pytest.approx(engine.IDLE_RPM, rel=0.01)


def test_wot_holds_at_or_below_rev_limit() -> None:
    rig = idling_rig()
    wot = rig.run(5.0, throttle_pct=100.0)
    assert ecu.REV_LIMIT_RPM == 6400.0
    assert any(out.mode is M.REV_LIMIT for _, out in wot)
    assert max(s.rpm for s, _ in wot) <= ecu.REV_LIMIT_RPM + 50.0
    assert min(s.rpm for s, _ in wot[-100:]) >= ecu.REV_RESUME_RPM - 250.0


def test_key_off_stops_engine() -> None:
    rig = idling_rig()
    trace = rig.run(3.0, ignition_on=False)
    assert all(out.mode is M.OFF and not out.combustion for _, out in trace)
    assert trace[-1][0].rpm == 0.0
