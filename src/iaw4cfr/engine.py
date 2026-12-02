"""Simplified, deterministic model of the Ford Rocam 1.0 Flex engine.

Produces the physical state the ECU sensors read, plus the motion-driven signals
(crank wheel, lambda, knock, vehicle speed). Pure simulation: the source diagram
(Ciclo Diag vol. 13) has no engine data, so each engine constant below is either an
assumption marked ``shortcut:`` or a reference value from an external guide (Ford
manual, Ciclo Diag application tables, Rocam OBD-II telemetry), not verified on the car.
No wall clock, no randomness: time advances only through ``Engine.step(dt_s)``.
"""

import math
from dataclasses import dataclass
from typing import Final

from iaw4cfr import sensors

# --- Engine constants (all assumed) -----------------------------------------------------
DISPLACEMENT_CC: Final = 999.0  # shortcut: nominal Rocam 1.0, not in source; confirm on engine
IDLE_RPM: Final = 850.0  # shortcut: idle with the IAC at IAC_BASE_STEPS and no A/C, assumed
IAC_BASE_STEPS: Final = 120.0  # shortcut: stepper position giving IDLE_RPM; = IAC park, assumed
RPM_PER_IAC_STEP: Final = 4.0  # shortcut: bypass air gain around the base, assumed
AC_LOAD_RPM: Final = 120.0  # shortcut: idle drop with the compressor engaged, assumed
REDLINE_RPM: Final = 6500.0  # guia externo (Ford/Ciclo/telemetria), não verificado no carro
CRANK_RPM: Final = 250.0  # shortcut: starter speed assumed, not in source; measure on engine
FIRING_MIN_RPM: Final = 150.0  # shortcut: min speed for combustion to catch, assumed
STALL_RPM: Final = 50.0  # shortcut: unfired spin-down snaps to 0 below this, assumed
RPM_TAU_S: Final = 0.3  # shortcut: rpm time constant assumed; fit to logged data
MAP_IDLE_KPA: Final = 35.0  # shortcut: idle vacuum assumed, not in source; confirm on engine
MAP_TAU_S: Final = 0.1  # shortcut: manifold fill time constant assumed
THERMOSTAT_C: Final = 95.0  # guia externo (Ford/Ciclo/telemetria), não verificado no carro
COOLANT_TAU_S: Final = 300.0  # shortcut: warm-up time constant assumed
# Above the thermostat the radiator alone cannot hold idle temperature: it creeps toward a
# heat-soak ceiling until the fan or ram air cools it below the fan cut-out.
HEAT_SOAK_C: Final = 110.0  # shortcut: no-airflow ceiling assumed; above the 108 A/C cut
COOLED_C: Final = 92.0  # shortcut: fan/ram-air equilibrium assumed, below the 95 fan cut-out
RADIATOR_TAU_S: Final = 60.0  # shortcut: open-thermostat time constant assumed
RAM_AIR_KMH: Final = 40.0  # shortcut: road speed whose airflow equals the fan, assumed
INTAKE_HEAT_SOAK: Final = 0.1  # shortcut: intake air gains 10% of coolant rise over ambient
LAMBDA_NO_COMBUSTION: Final = 2.0  # shortcut: pure air is lambda=inf, capped for the model

# --- Battery and alternator (all assumed) -----------------------------------------------
# The guide cites a 13.8-14.4 V charging band from Rocam OBD-II telemetry; one level here.
BATTERY_REST_V: Final = 12.6  # shortcut: charged lead-acid at rest, assumed
BATTERY_CRANK_V: Final = 10.8  # shortcut: sag under starter load, assumed
ALTERNATOR_V: Final = 14.1  # shortcut: regulator setpoint inside the 13.8-14.4 V band
ALTERNATOR_MIN_RPM: Final = 600.0  # shortcut: charges from just under idle, assumed
BATTERY_TAU_S: Final = 0.2  # shortcut: first-order voltage response, assumed

# --- Signals (all assumed) --------------------------------------------------------------
# Crank sensor on ECU pins 53/67.
CKP_TEETH: Final = 36  # shortcut: 36-1 crank wheel assumed, not in source; confirm on engine
CKP_MISSING: Final = 1  # shortcut: 36-1 crank wheel assumed, not in source; confirm on engine
CKP_PITCH_DEG: Final = 360.0 / CKP_TEETH
# Narrowband lambda sensor on ECU pins 1/20.
LAMBDA_RICH_V: Final = 0.85  # shortcut: typical zirconia rich level assumed, not in source
LAMBDA_LEAN_V: Final = 0.05  # shortcut: typical zirconia lean level assumed, not in source
LAMBDA_NOT_READY_V: Final = 0.45  # shortcut: cold-sensor bias assumed, not in source
LAMBDA_SWITCH_WIDTH: Final = 0.01  # shortcut: switching steepness around lambda=1 assumed
# Downstream (post-catalyst) O2 sensor: ASSUMED, not in source. The wiring diagram shows one
# heated sensor only (pins 1/9/20); OBD-BR2 catalyst monitoring normally implies a second.
# shortcut: catalyst oxygen storage as a first-order filter on the upstream lambda plus a
# rich offset; replace with a storage-capacity model if a catalyst monitor is added.
CAT_STORAGE_TAU_S: Final = 5.0  # shortcut: assumed smoothing of a healthy catalyst
POST_CAT_LAMBDA_OFFSET: Final = 0.019  # shortcut: makes a healthy cat read ~0.67 V at lambda 1
POST_CAT_SWITCH_WIDTH: Final = 0.03  # shortcut: flatter than upstream, assumed
# Knock sensor on ECU pins 70/56/63.
KNOCK_NOISE_V_PER_RPM: Final = 0.05 / 1000.0  # shortcut: background 50 mV/krpm assumed
KNOCK_FACTOR: Final = 5.0  # shortcut: knock raises amplitude 5x over background, assumed
# Vehicle speed sensor on ECU pin 50.
# guia externo (Ford/Ciclo/telemetria), não verificado no carro. Consistent with
# ~8 pulses per wheel rev on 175/65 R14 (~506 rev/km); the guide's "x final drive"
# explanation does not match the number.
VSS_PULSES_PER_KM: Final = 4050.0

SECONDS_PER_MINUTE: Final = 60.0
SECONDS_PER_HOUR: Final = 3600.0
CYCLE_DEG: Final = 720.0  # four-stroke cycle


@dataclass(frozen=True, slots=True)
class EngineState:
    time_s: float
    rpm: float
    crank_angle_deg: float  # 0-720, four-stroke cycle
    map_kpa: float
    coolant_c: float
    intake_air_c: float
    throttle_pct: float
    vehicle_speed_kmh: float
    lambda_actual: float
    battery_v: float


def _approach(value: float, target: float, dt_s: float, tau_s: float) -> float:
    """Exact first-order step: stable for any dt."""
    return target + (value - target) * math.exp(-dt_s / tau_s)


class Engine:
    """First-order engine model; ``step`` advances it and returns the new state."""

    def __init__(self, ambient_c: float, baro_kpa: float) -> None:
        if not MAP_IDLE_KPA < baro_kpa <= sensors.MAP_RANGE_KPA[1]:
            hi = sensors.MAP_RANGE_KPA[1]
            raise ValueError(f"baro_kpa={baro_kpa} outside ({MAP_IDLE_KPA}, {hi}]")
        self.ambient_c = ambient_c
        self.baro_kpa = baro_kpa
        self.state = EngineState(
            time_s=0.0,
            rpm=0.0,
            crank_angle_deg=0.0,
            map_kpa=baro_kpa,
            coolant_c=ambient_c,
            intake_air_c=ambient_c,
            throttle_pct=0.0,
            vehicle_speed_kmh=0.0,
            lambda_actual=LAMBDA_NO_COMBUSTION,
            battery_v=BATTERY_REST_V,
        )

    def step(
        self,
        dt_s: float,
        *,
        throttle_pct: float,
        starter_on: bool,
        combustion: bool,
        lambda_cmd: float = 1.0,
        vehicle_speed_kmh: float = 0.0,
        fan_on: bool = False,
        iac_steps: float = IAC_BASE_STEPS,
        ac_load: bool = False,
    ) -> EngineState:
        """Advance by ``dt_s``. ``combustion`` is the ECU's fuel-and-spark permission."""
        if not dt_s > 0.0:
            raise ValueError(f"dt_s={dt_s} must be > 0")
        if not 0.0 <= throttle_pct <= 100.0:
            raise ValueError(f"throttle_pct={throttle_pct} outside [0, 100]")
        if not lambda_cmd > 0.0:
            raise ValueError(f"lambda_cmd={lambda_cmd} must be > 0")
        if not vehicle_speed_kmh >= 0.0:
            raise ValueError(f"vehicle_speed_kmh={vehicle_speed_kmh} must be >= 0")
        if not iac_steps >= 0.0:
            raise ValueError(f"iac_steps={iac_steps} must be >= 0")
        s = self.state
        open_frac = throttle_pct / 100.0

        firing = combustion and s.rpm >= FIRING_MIN_RPM
        if firing:
            idle_rpm = IDLE_RPM + (iac_steps - IAC_BASE_STEPS) * RPM_PER_IAC_STEP
            idle_rpm = max(idle_rpm - (AC_LOAD_RPM if ac_load else 0.0), 0.0)
            target_rpm = idle_rpm + open_frac * (REDLINE_RPM - idle_rpm)
        else:
            target_rpm = CRANK_RPM if starter_on else 0.0
        rpm = _approach(s.rpm, target_rpm, dt_s, RPM_TAU_S)
        if not firing and not starter_on and rpm < STALL_RPM:
            rpm = 0.0

        # Vacuum grows with speed up to idle; a stopped engine reads baro.
        map_running = MAP_IDLE_KPA + open_frac * (self.baro_kpa - MAP_IDLE_KPA)
        map_target = self.baro_kpa - (self.baro_kpa - map_running) * min(rpm / IDLE_RPM, 1.0)
        map_kpa = _approach(s.map_kpa, map_target, dt_s, MAP_TAU_S)

        # shortcut: fan or ram air pulls a warm engine to COOLED_C, a bit under the
        # thermostat; model the wax element's opening band if highway temps matter.
        cooled = fan_on or vehicle_speed_kmh >= RAM_AIR_KMH
        if rpm <= 0.0:
            coolant_c = _approach(s.coolant_c, self.ambient_c, dt_s, COOLANT_TAU_S)
        elif cooled and s.coolant_c > COOLED_C:
            coolant_c = _approach(s.coolant_c, COOLED_C, dt_s, RADIATOR_TAU_S)
        elif s.coolant_c < THERMOSTAT_C:  # thermostat closed: warm-up
            coolant_c = _approach(s.coolant_c, HEAT_SOAK_C, dt_s, COOLANT_TAU_S)
        else:  # thermostat open, too little airflow: heat soak
            coolant_c = _approach(s.coolant_c, HEAT_SOAK_C, dt_s, RADIATOR_TAU_S)

        if starter_on:
            battery_target = BATTERY_CRANK_V
        elif rpm >= ALTERNATOR_MIN_RPM:
            battery_target = ALTERNATOR_V
        else:
            battery_target = BATTERY_REST_V

        self.state = EngineState(
            time_s=s.time_s + dt_s,
            rpm=rpm,
            crank_angle_deg=(s.crank_angle_deg + rpm / SECONDS_PER_MINUTE * 360.0 * dt_s)
            % CYCLE_DEG,
            map_kpa=map_kpa,
            coolant_c=coolant_c,
            intake_air_c=self.ambient_c + INTAKE_HEAT_SOAK * (coolant_c - self.ambient_c),
            throttle_pct=throttle_pct,
            vehicle_speed_kmh=vehicle_speed_kmh,
            # shortcut: no transport delay or mixing lag; add one if the ECU loop needs it.
            lambda_actual=lambda_cmd if firing else LAMBDA_NO_COMBUSTION,
            battery_v=_approach(s.battery_v, battery_target, dt_s, BATTERY_TAU_S),
        )
        return self.state


def ckp_tooth(crank_angle_deg: float) -> int | None:
    """Tooth index under the crank sensor, or None inside the missing-tooth gap."""
    tooth = int((crank_angle_deg % 360.0) // CKP_PITCH_DEG)
    return tooth if tooth < CKP_TEETH - CKP_MISSING else None


def ckp_frequency_hz(rpm: float) -> float:
    """Tooth-pitch frequency at the crank sensor (counts the missing positions too)."""
    return rpm / SECONDS_PER_MINUTE * CKP_TEETH


def lambda_voltage(lambda_actual: float, *, sensor_ready: bool) -> float:
    """Narrowband zirconia output: rich > 0.6 V, lean < 0.3 V, bias when cold."""
    if not sensor_ready:
        return LAMBDA_NOT_READY_V
    mid = (LAMBDA_RICH_V + LAMBDA_LEAN_V) / 2.0
    half = (LAMBDA_RICH_V - LAMBDA_LEAN_V) / 2.0
    return mid + half * math.tanh((1.0 - lambda_actual) / LAMBDA_SWITCH_WIDTH)


def post_cat_voltage(lambda_filtered: float) -> float:
    """Downstream O2 behind a healthy catalyst; ``lambda_filtered`` is the upstream lambda
    after the ``CAT_STORAGE_TAU_S`` filter, so only sustained rich/lean moves it."""
    mid = (LAMBDA_RICH_V + LAMBDA_LEAN_V) / 2.0
    half = (LAMBDA_RICH_V - LAMBDA_LEAN_V) / 2.0
    x = (1.0 - lambda_filtered + POST_CAT_LAMBDA_OFFSET) / POST_CAT_SWITCH_WIDTH
    return mid + half * math.tanh(x)


def knock_amplitude_v(rpm: float, *, knocking: bool) -> float:
    """Knock sensor amplitude: mechanical noise rising with rpm, amplified when knocking."""
    noise_v = KNOCK_NOISE_V_PER_RPM * rpm
    return noise_v * KNOCK_FACTOR if knocking else noise_v


def vss_frequency_hz(speed_kmh: float) -> float:
    """Vehicle speed sensor pulse frequency."""
    return speed_kmh / SECONDS_PER_HOUR * VSS_PULSES_PER_KM


def _clamp(value: float, rng: tuple[float, float]) -> float:
    return min(max(value, rng[0]), rng[1])


def sensor_voltages(state: EngineState) -> dict[str, float]:
    """Analog sensor voltages for ``state``.

    The model can leave a sensor's table span (e.g. -10 degC ambient), where
    ``iaw4cfr.sensors`` raises; clamp to the span first so this never raises.
    """
    return {
        "air_temp_v": sensors.air_temp_voltage(
            _clamp(state.intake_air_c, sensors.AIR_TEMP_RANGE_C)
        ),
        "coolant_v": sensors.coolant_temp_voltage(
            _clamp(state.coolant_c, sensors.COOLANT_TEMP_RANGE_C)
        ),
        "map_v": sensors.map_voltage(_clamp(state.map_kpa, sensors.MAP_RANGE_KPA)),
    }
