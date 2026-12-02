"""ECU core: input conditioning, engine operating mode and combustion permission.

Reads raw signals as the ECU sees them (volts, Hz, key line), converts them to physical
values and decides whether fuel and spark are granted. Deterministic: state changes only
through ``Ecu.step``. Fuel/ignition maps, actuators, immobilizer and DTCs build on this
and are not modeled here.
"""

from collections.abc import Callable
from dataclasses import dataclass
from enum import Enum
from typing import Final

from iaw4cfr import engine, sensors

# --- ADC (assumed, see sensors.adc_counts) ---------------------------------------------
ADC_BITS: Final = 10  # shortcut: real IAW 4CFR resolution not in source
ADC_VREF_V: Final = 5.0  # shortcut: real IAW 4CFR reference not in source
ADC_LSB_V: Final = ADC_VREF_V / ((1 << ADC_BITS) - 1)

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


class EngineMode(Enum):
    OFF = "off"  # key off
    STOPPED = "stopped"  # key on, 0 rpm
    CRANK = "crank"
    IDLE = "idle"
    RUN = "run"
    OVERRUN_CUT = "overrun_cut"  # closed-throttle decel fuel cut
    REV_LIMIT = "rev_limit"


COMBUSTION_MODES: Final = frozenset({EngineMode.CRANK, EngineMode.IDLE, EngineMode.RUN})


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


class Ecu:
    """Holds the operating mode between steps."""

    def __init__(self) -> None:
        self.mode = EngineMode.OFF

    def step(self, dt_s: float, inputs: EcuInputs) -> EcuOutputs:
        if not dt_s > 0.0:
            raise ValueError(f"dt_s={dt_s} must be > 0")
        faults: set[str] = set()

        def read(name: str, volts: float, inverse: Callable[[float], float], limp: float) -> float:
            try:
                return inverse(quantize(volts))
            except ValueError:
                faults.add(name)
                return limp

        coolant_c = read(
            SENSOR_COOLANT, inputs.coolant_v, sensors.coolant_temp_from_voltage, LIMP_COOLANT_C
        )
        air_temp_c = read(
            SENSOR_AIR_TEMP, inputs.air_temp_v, sensors.air_temp_from_voltage, LIMP_AIR_TEMP_C
        )
        map_kpa = read(SENSOR_MAP, inputs.map_v, sensors.map_pressure_kpa, LIMP_MAP_KPA)
        rpm = inputs.ckp_frequency_hz * engine.SECONDS_PER_MINUTE / engine.CKP_TEETH

        self.mode = next_mode(
            self.mode, ignition_on=inputs.ignition_on, rpm=rpm, throttle_pct=inputs.throttle_pct
        )
        return EcuOutputs(
            mode=self.mode,
            rpm=rpm,
            map_kpa=map_kpa,
            coolant_c=coolant_c,
            air_temp_c=air_temp_c,
            throttle_pct=inputs.throttle_pct,
            combustion=self.mode in COMBUSTION_MODES,
            sensor_faults=frozenset(faults),
        )
