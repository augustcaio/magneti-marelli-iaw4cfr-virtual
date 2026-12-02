"""ECU core: input conditioning, engine operating mode and combustion permission.

Reads raw signals as the ECU sees them (volts, Hz, key line), converts them to physical
values, decides whether fuel and spark are granted and computes them (see
``iaw4cfr.fuel_ignition``). Deterministic: state changes only through ``Ecu.step``.
Pin-level output commands come from ``iaw4cfr.actuators``; the key check from
``iaw4cfr.immobilizer``; DTCs and MIL from ``iaw4cfr.diagnostics``. Electrical drive
timing is not modeled here.
"""

import logging
from collections.abc import Callable
from dataclasses import dataclass
from enum import Enum
from typing import Final

from iaw4cfr import actuators, diagnostics, engine, fuel_ignition, sensors
from iaw4cfr.diagnostics import FreezeFrame
from iaw4cfr.immobilizer import Immobilizer, ImmoStatus

logger = logging.getLogger(__name__)

# --- ADC (assumed, see sensors.adc_counts) ---------------------------------------------
ADC_BITS: Final = 10  # shortcut: real IAW 4CFR resolution not in source
ADC_VREF_V: Final = 5.0  # shortcut: real IAW 4CFR reference not in source
ADC_LSB_V: Final = ADC_VREF_V / ((1 << ADC_BITS) - 1)
BATTERY_DIVIDER: Final = 4.0  # shortcut: real divider not in source; 20 V reads as 5 V

# --- Limp-home substitutes when a sensor reads out of range (all assumed) ---------------
LIMP_COOLANT_C: Final = 80.0  # shortcut: near-warm default, assumed; confirm on real ECU
LIMP_AIR_TEMP_C: Final = 25.0  # shortcut: mild ambient default, assumed
LIMP_MAP_KPA: Final = 100.0  # shortcut: fixed ~baro; estimate from rpm/throttle if needed

# --- Mode thresholds (all assumed, not in source) ----------------------------------------
CRANK_EXIT_RPM: Final = 400.0  # shortcut: CRANK -> running at or above this
STALL_RPM: Final = 300.0  # shortcut: running -> CRANK below this (hysteresis vs 400)
CLOSED_THROTTLE_PCT: Final = 1.0  # shortcut: throttle at or below this counts as closed
OVERRUN_CUT_RPM: Final = 1500.0  # shortcut: closed-throttle fuel cut above this
OVERRUN_RESUME_RPM: Final = 1200.0  # shortcut: fuel back below this
# shortcut: the engine model's firing target tops out at REDLINE and only approaches it
# asymptotically, so the limiter sits just below; move to REDLINE once the model overshoots.
REV_LIMIT_RPM: Final = engine.REDLINE_RPM - 100.0
REV_RESUME_RPM: Final = REV_LIMIT_RPM - 200.0

SENSOR_AIR_TEMP: Final = "air_temp"
SENSOR_COOLANT: Final = "coolant"
SENSOR_MAP: Final = "map"


@dataclass(frozen=True, slots=True)
class EcuInputs:
    ignition_on: bool  # pin 47, line 15 (key on)
    air_temp_v: float
    coolant_v: float
    map_v: float
    ckp_frequency_hz: float
    # shortcut: source has no TPS transfer curve (sensors.py), so the ECU gets percent.
    throttle_pct: float
    lambda_v: float
    vss_frequency_hz: float
    ac_request: bool = False  # A/C switch; last with a default so old call sites work
    immo_response: tuple[bytes, bytes] | None = None  # (key_id, mac) from the transponder
    battery_v: float = 12.6  # supply voltage; last with a default so old call sites work
    # shortcut: stands in for the main-tank fuel-level jump the real ECU sees from the panel
    # (no fuel-level input in source); True for one step reopens the ethanol learning window.
    refuel: bool = False


class EngineMode(Enum):
    OFF = "off"  # key off
    STOPPED = "stopped"  # key on, 0 rpm
    CRANK = "crank"
    IDLE = "idle"
    RUN = "run"
    OVERRUN_CUT = "overrun_cut"  # closed-throttle decel fuel cut
    REV_LIMIT = "rev_limit"


COMBUSTION_MODES: Final = frozenset({EngineMode.CRANK, EngineMode.IDLE, EngineMode.RUN})
RUNNING_MODES: Final = frozenset(
    {EngineMode.IDLE, EngineMode.RUN, EngineMode.OVERRUN_CUT, EngineMode.REV_LIMIT}
)
CLOSED_LOOP_MODES: Final = frozenset({EngineMode.IDLE, EngineMode.RUN})


@dataclass(frozen=True, slots=True)
class EcuOutputs:
    mode: EngineMode
    rpm: float
    map_kpa: float
    coolant_c: float
    air_temp_c: float
    throttle_pct: float
    combustion: bool
    sensor_faults: frozenset[str]
    injection_ms: float  # 0 when no combustion
    advance_deg: float  # deg BTDC
    lambda_target: float
    fuel_trim: float
    ethanol_frac: float  # learned blend, 0 gasoline .. 1 hydrated ethanol
    actuators: actuators.ActuatorCommands
    immo_challenge: bytes | None  # sent on the transceiver line, pins 4/13 (p. 188)
    immo_authorized: bool
    dtcs_active: tuple[str, ...]  # confirmed and not healed
    dtcs_stored: tuple[str, ...]  # confirmed since the last clear, in order
    mil_on: bool  # flag only: real MIL path unconfirmed, see iaw4cfr.diagnostics
    battery_v: float  # as read through the divider and ADC
    long_term_trim: float = 1.0  # learned multiplier; injection uses fuel_trim * this
    immo_status: ImmoStatus | None = None  # None = immobilizer not fitted
    immo_locked_out: bool = False


def quantize(volts: float) -> float:
    """Volts as the ECU reads them after the ADC."""
    return sensors.adc_counts(volts, bits=ADC_BITS, vref=ADC_VREF_V) * ADC_LSB_V


def next_mode(
    prev: EngineMode, *, ignition_on: bool, rpm: float, throttle_pct: float
) -> EngineMode:
    """Mode transition table; hysteresis comes from looking at ``prev``."""
    if not ignition_on:
        return EngineMode.OFF
    if rpm <= 0.0:
        return EngineMode.STOPPED
    starting = prev in (EngineMode.OFF, EngineMode.STOPPED, EngineMode.CRANK)
    if rpm < (CRANK_EXIT_RPM if starting else STALL_RPM):
        return EngineMode.CRANK
    if rpm >= (REV_RESUME_RPM if prev is EngineMode.REV_LIMIT else REV_LIMIT_RPM):
        return EngineMode.REV_LIMIT
    closed = throttle_pct <= CLOSED_THROTTLE_PCT
    cut_rpm = OVERRUN_RESUME_RPM if prev is EngineMode.OVERRUN_CUT else OVERRUN_CUT_RPM
    if closed and rpm > cut_rpm:
        return EngineMode.OVERRUN_CUT
    return EngineMode.IDLE if closed else EngineMode.RUN


def closed_loop_active(mode: EngineMode, *, coolant_c: float, run_time_s: float) -> bool:
    """Lambda PI runs only warm, with a ready sensor, in IDLE or RUN."""
    return (
        mode in CLOSED_LOOP_MODES
        and coolant_c >= fuel_ignition.CLOSED_LOOP_COOLANT_C
        and run_time_s >= fuel_ignition.LAMBDA_SENSOR_WARMUP_S
    )


class Ecu:
    """Holds the operating mode, lambda loop, learned ethanol blend and LTFT between steps.

    Ethanol learns only inside ``FLEX_WINDOW_S`` of closed-loop time after power-up (blend
    unknown) or a ``refuel`` input; outside it the long-term trim learns instead, so the two
    never fight over the same STFT bias.

    ``immobilizer=None`` is an explicit simulator configuration, "immobilizer not fitted",
    and always authorizes; it is not a fallback. A fitted immobilizer fails closed: no
    authorization, or any error in its path, means no combustion and a blocked starter.
    """

    def __init__(self, ethanol_frac: float = 0.0, immobilizer: Immobilizer | None = None) -> None:
        fuel_ignition.stoich_afr(ethanol_frac)  # validates the range
        self.mode = EngineMode.OFF
        self.ethanol_frac = ethanol_frac  # shortcut: not persisted across power cycles
        self.loop = fuel_ignition.LambdaLoop()
        self.long_term_trim = 1.0  # shortcut: not persisted across power cycles
        self.flex_window_s = fuel_ignition.FLEX_WINDOW_S  # closed-loop time left to learn
        self.run_time_s = 0.0  # since start; stands in for lambda sensor heating
        self.outputs = actuators.ActuatorState()
        self.immobilizer = immobilizer
        self.time_s = 0.0  # since power-up, stamps freeze frames
        self.diagnostics = diagnostics.Diagnostics()

    def step(self, dt_s: float, inputs: EcuInputs) -> EcuOutputs:
        if not dt_s > 0.0:
            raise ValueError(f"dt_s={dt_s} must be > 0")
        self.time_s += dt_s
        faults: set[str] = set()
        checks: dict[str, bool] = {}

        def read(
            name: str,
            volts: float,
            inverse: Callable[[float], float],
            limp: float,
            codes: tuple[str, str],
        ) -> float:
            v = quantize(volts)
            circuit = diagnostics.circuit_checks(v, low=codes[0], high=codes[1])
            checks.update(circuit)
            if any(circuit.values()):  # e.g. MAP open: 5.0 V still inverts inside tolerance
                faults.add(name)
                return limp
            try:
                return inverse(v)
            except ValueError:
                faults.add(name)
                return limp

        coolant_c = read(
            SENSOR_COOLANT,
            inputs.coolant_v,
            sensors.coolant_temp_from_voltage,
            LIMP_COOLANT_C,
            (diagnostics.P0117, diagnostics.P0118),
        )
        air_temp_c = read(
            SENSOR_AIR_TEMP,
            inputs.air_temp_v,
            sensors.air_temp_from_voltage,
            LIMP_AIR_TEMP_C,
            (diagnostics.P0112, diagnostics.P0113),
        )
        map_kpa = read(
            SENSOR_MAP,
            inputs.map_v,
            sensors.map_pressure_kpa,
            LIMP_MAP_KPA,
            (diagnostics.P0107, diagnostics.P0108),
        )
        rpm = inputs.ckp_frequency_hz * engine.SECONDS_PER_MINUTE / engine.CKP_TEETH
        battery_v = quantize(inputs.battery_v / BATTERY_DIVIDER) * BATTERY_DIVIDER

        self.mode = next_mode(
            self.mode, ignition_on=inputs.ignition_on, rpm=rpm, throttle_pct=inputs.throttle_pct
        )
        authorized, challenge = self._immo_step(dt_s, inputs)
        combustion = authorized and self.mode in COMBUSTION_MODES
        stopped = self.mode in (EngineMode.OFF, EngineMode.STOPPED)
        self.run_time_s = 0.0 if stopped else self.run_time_s + dt_s

        active = closed_loop_active(self.mode, coolant_c=coolant_c, run_time_s=self.run_time_s)
        lambda_v = quantize(inputs.lambda_v)
        self.loop = fuel_ignition.lambda_loop_step(
            self.loop, lambda_v=lambda_v, dt_s=dt_s, active=active
        )
        if inputs.refuel:
            self.flex_window_s = fuel_ignition.FLEX_WINDOW_S
        if active and self.flex_window_s > 0.0:
            self.flex_window_s -= dt_s
            self.ethanol_frac = fuel_ignition.learn_ethanol(
                self.ethanol_frac, self.loop.integral, dt_s
            )
        elif active:
            self.long_term_trim = fuel_ignition.learn_ltft(
                self.long_term_trim, self.loop.integral, dt_s
            )
        correction = self.loop.trim * self.long_term_trim

        enrich = fuel_ignition.warmup_enrichment(coolant_c)
        if self.mode is EngineMode.CRANK:
            enrich *= fuel_ignition.crank_enrichment(coolant_c)
        lambda_target = 1.0 / enrich
        pulse_ms = 0.0
        if combustion:
            pulse_ms = fuel_ignition.injection_ms(
                fuel_ignition.air_mass_mg(map_kpa, air_temp_c, rpm),
                fuel_ignition.stoich_afr(self.ethanol_frac),
                lambda_target,
                correction,
            )
        advance = fuel_ignition.advance_deg(rpm, map_kpa, coolant_c)
        self.outputs, commands = actuators.actuator_step(
            self.outputs,
            dt_s,
            ignition_on=inputs.ignition_on,
            cranking=self.mode is EngineMode.CRANK,
            running=self.mode in RUNNING_MODES,
            idle=self.mode is EngineMode.IDLE,
            rpm=rpm,
            coolant_c=coolant_c,
            throttle_pct=inputs.throttle_pct,
            ethanol_frac=self.ethanol_frac,
            closed_loop=active,
            combustion=combustion,
            injection_ms=pulse_ms,
            advance_deg=advance,
            ac_request=inputs.ac_request,
            start_allowed=authorized,
        )
        if active:
            checks.update(diagnostics.lambda_checks(lambda_v, correction))
        checks.update(diagnostics.battery_checks(battery_v, running=self.mode in RUNNING_MODES))
        if self.immobilizer is not None and self.immobilizer.status is not ImmoStatus.WAITING:
            checks[diagnostics.P0513] = self.immobilizer.status is ImmoStatus.DENIED
        if inputs.ignition_on:  # key off: ECU unpowered, nothing is tested
            frame = FreezeFrame(rpm, coolant_c, map_kpa, air_temp_c, self.mode.value, self.time_s)
            self.diagnostics.step(dt_s, checks, frame)
        return EcuOutputs(
            mode=self.mode,
            rpm=rpm,
            map_kpa=map_kpa,
            coolant_c=coolant_c,
            air_temp_c=air_temp_c,
            throttle_pct=inputs.throttle_pct,
            combustion=combustion,
            sensor_faults=frozenset(faults),
            injection_ms=pulse_ms,
            advance_deg=advance,
            lambda_target=lambda_target,
            fuel_trim=self.loop.trim,
            ethanol_frac=self.ethanol_frac,
            actuators=commands,
            immo_challenge=challenge,
            immo_authorized=authorized,
            dtcs_active=self.diagnostics.active,
            dtcs_stored=self.diagnostics.stored,
            mil_on=self.diagnostics.mil_on,
            battery_v=battery_v,
            long_term_trim=self.long_term_trim,
            immo_status=None if self.immobilizer is None else self.immobilizer.status,
            immo_locked_out=self.immobilizer is not None and self.immobilizer.locked_out,
        )

    def freeze_frame(self, code: str) -> FreezeFrame | None:
        return self.diagnostics.freeze_frame(code)

    def clear_dtcs(self) -> None:
        """Scan-tool style clear of active and stored codes and their freeze frames."""
        self.diagnostics.clear()

    def _immo_step(self, dt_s: float, inputs: EcuInputs) -> tuple[bool, bytes | None]:
        """(authorized, challenge on the line); any error here fails closed."""
        if self.immobilizer is None:
            return True, None
        try:
            status = self.immobilizer.step(
                dt_s, ignition_on=inputs.ignition_on, response=inputs.immo_response
            )
        except Exception:  # fail closed on anything; malformed responses just deny
            logger.exception("immobilizer error, start denied")
            return False, None
        return status is ImmoStatus.AUTHORIZED, self.immobilizer.challenge
