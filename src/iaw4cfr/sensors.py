"""Electrical models of the IAW 4CFR analog sensors.

Each sensor maps a physical value to what the ECU sees (volts or ohms) and back.
Source: Ciclo Diag vol. 13 "Flex 1", pp. 190-193. Facts and equations only.

Out-of-range rule: every function raises ``ValueError`` when its input lies outside the
sensor's physical range, which is the span of the source table. Inverses accept the
image of that span widened by the source's voltage tolerance (so the table's own edge
rows, e.g. 4.999 V on p. 193, are accepted) and clamp the result to the physical range.
``adc_counts`` saturates instead, as a real ADC does.
"""

import math
from typing import Final

# --- NTC temperature sensors (pp. 191-192) ---------------------------------------------
# Both pages: Untc = 5.0 / (1 + 20600 / Rntc) +-5%, i.e. 5 V via a 20.6 kOhm pull-up.
NTC_SUPPLY_V: Final = 5.0  # p. 191/192, voltage equation
NTC_PULLUP_OHM: Final = 20600.0  # p. 191/192, voltage equation
NTC_VOLTAGE_TOLERANCE: Final = 0.05  # p. 191/192, "+-5%"
NTC_RESISTANCE_TOLERANCE: Final = 0.10  # p. 191/192, "+-10%"
KELVIN_OFFSET: Final = 273.0  # p. 191/192 equations use T+273, not 273.15

# Air temp, ECU pins 55/61: ln(Rntc) = 3683/(T+273) - 2.19 (p. 191)
AIR_B_K: Final = 3683.0  # p. 191
AIR_LN_OFFSET: Final = 2.19  # p. 191
AIR_TEMP_RANGE_C: Final = (0.0, 100.0)  # p. 191, table span

# Coolant temp, ECU pins 54/62: ln(Rntc) = 3900/(T+273) - 2.75 (p. 192)
COOLANT_B_K: Final = 3900.0  # p. 192
COOLANT_LN_OFFSET: Final = 2.75  # p. 192
COOLANT_TEMP_RANGE_C: Final = (0.0, 120.0)  # p. 192, table span

# --- MAP sensor, ECU pins 75/61 (p. 193) -----------------------------------------------
# U = 4.05 * P(bar) + 0.017. The printed inverse P = 0.25*U - 0.0043 is NOT the algebraic
# inverse (1/4.05 = 0.2469) and reads ~1.25% high; we invert U = f(P) exactly instead.
MAP_V_PER_BAR: Final = 4.05  # p. 193
MAP_OFFSET_V: Final = 0.017  # p. 193
MAP_VOLTAGE_TOLERANCE: Final = 0.03  # p. 193, "+-3%"
MAP_RANGE_KPA: Final = (10.0, 123.0)  # p. 193, table span
KPA_PER_BAR: Final = 100.0

# --- Throttle position sensor (p. 190) -------------------------------------------------
# Only end-point resistances per ECU pin pair: (closed, wide open) ohms, +-5%.
# Gap: no transfer curve, supply or signal pin, and the values do not add up as an ideal
# potentiometer (closed 3508 + 1706 != 3900), so no position->voltage model is made.
TPS_RESISTANCE_OHM: Final = {  # p. 190
    (60, 76): (3900.0, 1260.0),
    (60, 54): (3508.0, 3508.0),
    (54, 76): (1706.0, 4350.0),
}
TPS_TOLERANCE: Final = 0.05  # p. 190, footnote "*"


def _check(name: str, value: float, lo: float, hi: float) -> None:
    if not lo <= value <= hi:
        raise ValueError(f"{name}={value} outside [{lo}, {hi}]")


def _ntc_resistance(temp_c: float, b_k: float, ln_offset: float) -> float:
    return math.exp(b_k / (temp_c + KELVIN_OFFSET) - ln_offset)


def _ntc_voltage(resistance_ohm: float) -> float:
    return NTC_SUPPLY_V / (1.0 + NTC_PULLUP_OHM / resistance_ohm)


def _ntc_temp(volts: float, b_k: float, ln_offset: float, rng: tuple[float, float]) -> float:
    lo, hi = rng
    v_hot = _ntc_voltage(_ntc_resistance(hi, b_k, ln_offset))
    v_cold = _ntc_voltage(_ntc_resistance(lo, b_k, ln_offset))
    _check(
        "volts", volts, v_hot * (1 - NTC_VOLTAGE_TOLERANCE), v_cold * (1 + NTC_VOLTAGE_TOLERANCE)
    )
    resistance = NTC_PULLUP_OHM * volts / (NTC_SUPPLY_V - volts)
    temp_c = b_k / (math.log(resistance) + ln_offset) - KELVIN_OFFSET
    return min(max(temp_c, lo), hi)


def air_temp_resistance(temp_c: float) -> float:
    """Air temp NTC resistance in ohms (p. 191)."""
    _check("temp_c", temp_c, *AIR_TEMP_RANGE_C)
    return _ntc_resistance(temp_c, AIR_B_K, AIR_LN_OFFSET)


def air_temp_voltage(temp_c: float) -> float:
    """Air temp signal in volts at ECU pins 55/61 (p. 191)."""
    return _ntc_voltage(air_temp_resistance(temp_c))


def air_temp_from_voltage(volts: float) -> float:
    """Air temp in degC from the signal voltage (exact inverse of ``air_temp_voltage``)."""
    return _ntc_temp(volts, AIR_B_K, AIR_LN_OFFSET, AIR_TEMP_RANGE_C)


def coolant_temp_resistance(temp_c: float) -> float:
    """Coolant temp NTC resistance in ohms (p. 192)."""
    _check("temp_c", temp_c, *COOLANT_TEMP_RANGE_C)
    return _ntc_resistance(temp_c, COOLANT_B_K, COOLANT_LN_OFFSET)


def coolant_temp_voltage(temp_c: float) -> float:
    """Coolant temp signal in volts at ECU pins 54/62 (p. 192)."""
    return _ntc_voltage(coolant_temp_resistance(temp_c))


def coolant_temp_from_voltage(volts: float) -> float:
    """Coolant temp in degC from the signal voltage (exact inverse of ``coolant_temp_voltage``)."""
    return _ntc_temp(volts, COOLANT_B_K, COOLANT_LN_OFFSET, COOLANT_TEMP_RANGE_C)


def map_voltage(pressure_kpa: float) -> float:
    """MAP signal in volts at ECU pins 75/61 (p. 193)."""
    _check("pressure_kpa", pressure_kpa, *MAP_RANGE_KPA)
    return MAP_V_PER_BAR * pressure_kpa / KPA_PER_BAR + MAP_OFFSET_V


def map_pressure_kpa(volts: float) -> float:
    """Manifold absolute pressure in kPa (exact inverse of ``map_voltage``)."""
    lo, hi = MAP_RANGE_KPA
    tol = MAP_VOLTAGE_TOLERANCE
    _check("volts", volts, map_voltage(lo) * (1 - tol), map_voltage(hi) * (1 + tol))
    pressure_kpa = (volts - MAP_OFFSET_V) / MAP_V_PER_BAR * KPA_PER_BAR
    return min(max(pressure_kpa, lo), hi)


def adc_counts(volts: float, *, bits: int = 10, vref: float = 5.0) -> int:
    """Ideal ADC reading, saturating at 0 and full scale.

    shortcut: the IAW 4CFR's real ADC resolution and reference are not in the source;
    10 bit / 5 V is assumed, pass the real values once known.
    """
    if bits < 1 or vref <= 0.0:
        raise ValueError(f"bad ADC config bits={bits} vref={vref}")
    full_scale = (1 << bits) - 1
    return round(min(max(volts, 0.0), vref) / vref * full_scale)
