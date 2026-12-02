"""Fuel and spark calculations: speed-density fueling, ignition advance, enrichment,
narrowband lambda PI, flex-fuel ethanol learning and long-term fuel trim.

Pure functions plus one frozen controller state. The source (Ciclo Diag vol. 13) gives
only the injector (14-17 ohm) and coil primary (0.9-1.3 ohm) resistances on p. 190, so
every map, curve and gain below is an assumption marked ``shortcut:``.
"""

from bisect import bisect_right
from collections.abc import Sequence
from dataclasses import dataclass
from typing import Final

from iaw4cfr import engine

# --- Actuators (p. 190) ------------------------------------------------------------------
INJECTOR_RESISTANCE_OHM: Final = (14.0, 17.0)  # p. 190, high-impedance injector
COIL_PRIMARY_RESISTANCE_OHM: Final = (0.9, 1.3)  # p. 190
# shortcut: flow/dead time assumed (~160 g/min at 3 bar, 14 V); add battery-voltage table.
INJECTOR_FLOW_MG_PER_MS: Final = 2.67
INJECTOR_DEAD_TIME_MS: Final = 0.8

# --- Engine geometry ---------------------------------------------------------------------
CYLINDERS: Final = 4  # shortcut: Rocam is an inline-4, not in source
CYLINDER_CC: Final = engine.DISPLACEMENT_CC / CYLINDERS
R_AIR_J_PER_KG_K: Final = 287.05
KELVIN_OFFSET: Final = 273.15
MG_PER_KG: Final = 1e6
M3_PER_CC: Final = 1e-6
PA_PER_KPA: Final = 1000.0

# --- Fuels -------------------------------------------------------------------------------
STOICH_AFR_GASOLINE: Final = 13.0  # shortcut: Brazilian E27 gasoline, assumed
STOICH_AFR_ETHANOL: Final = 9.0  # shortcut: hydrated ethanol (E100 hidratado), assumed

# --- Maps (all assumed; calibrate on a dyno) ---------------------------------------------
VE_RPM: Final = (800.0, 2000.0, 3500.0, 5000.0, 6000.0)  # shortcut: coarse VE axis
VE: Final = (0.60, 0.80, 0.88, 0.85, 0.78)  # shortcut: generic 2-valve NA VE curve

ADV_RPM: Final = (800.0, 1500.0, 2500.0, 4000.0, 6000.0)  # shortcut: coarse spark axis
ADV_MAP_KPA: Final = (30.0, 60.0, 100.0)  # shortcut: coarse load axis
ADV_DEG: Final = (  # shortcut: generic NA spark map, deg BTDC, rows = MAP
    (12.0, 26.0, 34.0, 38.0, 38.0),
    (10.0, 22.0, 28.0, 32.0, 33.0),
    (8.0, 14.0, 20.0, 25.0, 27.0),
)
COLD_ADV_COOLANT_C: Final = (0.0, 60.0)  # shortcut: cold spark correction axis
COLD_ADV_DEG: Final = (6.0, 0.0)  # shortcut: extra advance when cold, assumed

WARMUP_COOLANT_C: Final = (0.0, 20.0, 40.0, 60.0)  # shortcut: warm-up enrichment axis
WARMUP_ENRICH: Final = (1.40, 1.25, 1.10, 1.0)  # shortcut: assumed curve, 1.0 when warm
CRANK_COOLANT_C: Final = (0.0, 20.0, 40.0, 60.0, 80.0)  # shortcut: crank enrichment axis
CRANK_ENRICH: Final = (3.0, 2.4, 1.9, 1.5, 1.3)  # shortcut: assumed; stays > 1 hot

# --- Narrowband lambda loop (all assumed) -----------------------------------------------
LAMBDA_SWITCH_V: Final = 0.45  # shortcut: above reads rich; typical zirconia midpoint
CLOSED_LOOP_COOLANT_C: Final = WARMUP_COOLANT_C[-1]  # warm-up enrichment is 1.0 from here
LAMBDA_SENSOR_WARMUP_S: Final = 20.0  # shortcut: unheated sensor ready time, assumed
PI_P: Final = 0.02  # shortcut: proportional jump on each switch, assumed
PI_KI_PER_S: Final = 0.25  # shortcut: integral ramp rate, assumed
TRIM_LIMIT: Final = 0.25  # shortcut: +-25% authority, assumed

# --- Flex learning (all assumed) ---------------------------------------------------------
FLEX_GAIN_PER_S: Final = 0.2  # shortcut: ethanol_frac rate per unit of integral trim
FLEX_DEADBAND: Final = 0.01  # shortcut: ignore integral offsets this small
# shortcut: closed-loop seconds of ethanol learning after a refuel or power-up (blend
# unknown); a real flex ECU times it from the fuel-level jump. Outside it the LTFT learns.
FLEX_WINDOW_S: Final = 180.0

# --- Long-term fuel trim (all assumed) ---------------------------------------------------
LTFT_GAIN_PER_S: Final = 0.05  # shortcut: slow integrator of the STFT bias, tau ~20 s
LTFT_DEADBAND: Final = 0.005  # shortcut: ignore integral offsets this small


def _clamp(value: float, lo: float, hi: float) -> float:
    return min(max(value, lo), hi)


def interp1(xs: Sequence[float], ys: Sequence[float], x: float) -> float:
    """Linear interpolation on ascending ``xs``, clamped at the edges."""
    if x <= xs[0]:
        return ys[0]
    if x >= xs[-1]:
        return ys[-1]
    i = bisect_right(xs, x)
    f = (x - xs[i - 1]) / (xs[i] - xs[i - 1])
    return ys[i - 1] + f * (ys[i] - ys[i - 1])


def interp2(
    xs: Sequence[float], ys: Sequence[float], table: Sequence[Sequence[float]], x: float, y: float
) -> float:
    """Bilinear interpolation; ``table[j][i]`` is at (xs[i], ys[j]); clamped at the edges."""
    return interp1(ys, [interp1(xs, row, x) for row in table], y)


def air_mass_mg(map_kpa: float, air_temp_c: float, rpm: float) -> float:
    """Trapped air per cylinder per cycle (ideal gas x VE)."""
    if not map_kpa > 0.0:
        raise ValueError(f"map_kpa={map_kpa} must be > 0")
    if not air_temp_c > -KELVIN_OFFSET:
        raise ValueError(f"air_temp_c={air_temp_c} below absolute zero")
    density = map_kpa * PA_PER_KPA / (R_AIR_J_PER_KG_K * (air_temp_c + KELVIN_OFFSET))
    return density * CYLINDER_CC * M3_PER_CC * interp1(VE_RPM, VE, rpm) * MG_PER_KG


def stoich_afr(ethanol_frac: float) -> float:
    """Stoichiometric AFR, linear between gasoline (0) and hydrated ethanol (1)."""
    if not 0.0 <= ethanol_frac <= 1.0:
        raise ValueError(f"ethanol_frac={ethanol_frac} outside [0, 1]")
    return STOICH_AFR_GASOLINE + ethanol_frac * (STOICH_AFR_ETHANOL - STOICH_AFR_GASOLINE)


def fuel_mg(air_mg: float, afr: float, lambda_target: float, trim: float) -> float:
    if not air_mg >= 0.0:
        raise ValueError(f"air_mg={air_mg} must be >= 0")
    for name, v in (("afr", afr), ("lambda_target", lambda_target), ("trim", trim)):
        if not v > 0.0:
            raise ValueError(f"{name}={v} must be > 0")
    return air_mg / (afr * lambda_target) * trim


def injection_ms(air_mg: float, afr: float, lambda_target: float, trim: float) -> float:
    """Injector pulse width including dead time."""
    return fuel_mg(air_mg, afr, lambda_target, trim) / INJECTOR_FLOW_MG_PER_MS + (
        INJECTOR_DEAD_TIME_MS
    )


def injected_fuel_mg(pulse_ms: float) -> float:
    """Inverse of the injector model: fuel delivered by ``pulse_ms``."""
    return max(pulse_ms - INJECTOR_DEAD_TIME_MS, 0.0) * INJECTOR_FLOW_MG_PER_MS


def warmup_enrichment(coolant_c: float) -> float:
    return interp1(WARMUP_COOLANT_C, WARMUP_ENRICH, coolant_c)


def crank_enrichment(coolant_c: float) -> float:
    return interp1(CRANK_COOLANT_C, CRANK_ENRICH, coolant_c)


def advance_deg(rpm: float, map_kpa: float, coolant_c: float) -> float:
    """Spark advance, deg BTDC: base map plus cold correction."""
    return interp2(ADV_RPM, ADV_MAP_KPA, ADV_DEG, rpm, map_kpa) + interp1(
        COLD_ADV_COOLANT_C, COLD_ADV_DEG, coolant_c
    )


@dataclass(frozen=True, slots=True)
class LambdaLoop:
    integral: float = 0.0
    trim: float = 1.0


def lambda_loop_step(loop: LambdaLoop, *, lambda_v: float, dt_s: float, active: bool) -> LambdaLoop:
    """Narrowband PI: rich lowers the trim, lean raises it. Inactive resets to trim 1.0."""
    if not active:
        return LambdaLoop()
    sign = -1.0 if lambda_v > LAMBDA_SWITCH_V else 1.0
    integral = _clamp(loop.integral + sign * PI_KI_PER_S * dt_s, -TRIM_LIMIT, TRIM_LIMIT)
    trim = _clamp(1.0 + integral + sign * PI_P, 1.0 - TRIM_LIMIT, 1.0 + TRIM_LIMIT)
    return LambdaLoop(integral=integral, trim=trim)


def learn_ethanol(ethanol_frac: float, integral: float, dt_s: float) -> float:
    """Move the blend so the trim drifts back to 1.0: lean (trim > 1) means more ethanol."""
    excess = abs(integral) - FLEX_DEADBAND
    if excess <= 0.0:
        return ethanol_frac
    step = FLEX_GAIN_PER_S * excess * dt_s
    return _clamp(ethanol_frac + (step if integral > 0.0 else -step), 0.0, 1.0)


def learn_ltft(ltft: float, integral: float, dt_s: float) -> float:
    """Long-term trim absorbs a persistent STFT bias so the short-term trim drifts back to 1.0."""
    excess = abs(integral) - LTFT_DEADBAND
    if excess <= 0.0:
        return ltft
    step = LTFT_GAIN_PER_S * excess * dt_s
    return _clamp(ltft + (step if integral > 0.0 else -step), 1.0 - TRIM_LIMIT, 1.0 + TRIM_LIMIT)
