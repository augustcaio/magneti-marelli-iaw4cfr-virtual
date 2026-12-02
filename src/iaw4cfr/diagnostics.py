"""On-board diagnostics: debounced fault detection, DTC memory with freeze frame, MIL.

Codes are the public generic SAE J2012 / ISO 15031-6 P0 codes. The real IAW 4CFR's
manufacturer-specific codes are not in our source (Ciclo Diag vol. 13), so every number
and timer below is an assumption.

Rules (kept simple on purpose):
- A check fails, passes, or is not run this step (absent from ``failing``).
- A code confirms after failing continuously for its confirm time; a shorter glitch is
  forgotten. It heals after passing continuously for ``HEAL_S``. Untested steps freeze
  both timers.
- A confirmed code stays stored (history) after healing, until ``clear``.
- The freeze frame is taken at the first confirmation since the last ``clear``.
- MIL is on while any confirmed code is active (confirmed and not healed).

Out of scope: OBD/KWP/CAN transport, persistence across power cycles, readiness monitors,
drive-cycle counting. MIL is exposed as a flag only: pin 8 is labeled "Pressao do oleo"
and the panel may be driven over CAN (pins 6/7), so the real MIL path is unconfirmed.
"""

from collections.abc import Mapping
from dataclasses import dataclass
from typing import Final

from iaw4cfr import fuel_ignition

# --- Codes (SAE J2012 generic P0; manufacturer codes not in source) ---------------------
P0107: Final = "P0107"  # MAP circuit low
P0108: Final = "P0108"  # MAP circuit high
P0112: Final = "P0112"  # IAT circuit low
P0113: Final = "P0113"  # IAT circuit high
P0117: Final = "P0117"  # ECT circuit low
P0118: Final = "P0118"  # ECT circuit high
P0134: Final = "P0134"  # O2 sensor no activity (bank 1 sensor 1)
P0171: Final = "P0171"  # system too lean
P0172: Final = "P0172"  # system too rich
P0513: Final = "P0513"  # invalid immobilizer key
P0562: Final = "P0562"  # system voltage low
P0563: Final = "P0563"  # system voltage high

# --- Thresholds and timers (all assumed) -------------------------------------------------
# shortcut: generic circuit limits on the ADC-quantized volts, not from source; confirm on
# the real ECU. All NTC table voltages (0.30..4.16 V) sit inside; the MAP table edge
# (123 kPa = 5.0 V) does not, so MAP above ~120.6 kPa reads as open. An NA engine stays
# near baro (~100 kPa = 4.07 V); revisit if a boosted or high-altitude-compensated map appears.
CIRCUIT_LOW_V: Final = 0.1
CIRCUIT_HIGH_V: Final = 4.9
CIRCUIT_CONFIRM_S: Final = 1.0  # shortcut: generic debounce, assumed
HEAL_S: Final = 3.0  # shortcut: real OBD heals over drive cycles; seconds here
LAMBDA_STUCK_V: Final = (0.35, 0.55)  # shortcut: narrowband mid band, assumed
LAMBDA_STUCK_S: Final = 5.0  # shortcut: assumed
# shortcut: must outlast a full gasoline -> ethanol tank switch, during which the trim
# pins at the clamp while the blend is learned (~9 s in the flex closed-loop rig), assumed.
TRIM_PINNED_S: Final = 30.0
IMMO_CONFIRM_S: Final = 0.0  # a denial is already final for the key cycle
BATTERY_LOW_V: Final = 11.0  # shortcut: generic limit, assumed
BATTERY_HIGH_V: Final = 15.5  # shortcut: generic limit, assumed
BATTERY_CONFIRM_S: Final = 5.0  # shortcut: assumed

CONFIRM_S: Final[Mapping[str, float]] = {
    P0107: CIRCUIT_CONFIRM_S,
    P0108: CIRCUIT_CONFIRM_S,
    P0112: CIRCUIT_CONFIRM_S,
    P0113: CIRCUIT_CONFIRM_S,
    P0117: CIRCUIT_CONFIRM_S,
    P0118: CIRCUIT_CONFIRM_S,
    P0134: LAMBDA_STUCK_S,
    P0171: TRIM_PINNED_S,
    P0172: TRIM_PINNED_S,
    P0513: IMMO_CONFIRM_S,
    P0562: BATTERY_CONFIRM_S,
    P0563: BATTERY_CONFIRM_S,
}


@dataclass(frozen=True, slots=True)
class FreezeFrame:
    rpm: float
    coolant_c: float
    map_kpa: float
    air_temp_c: float
    mode: str  # EngineMode.value; a str keeps this module free of an ecu import cycle
    time_s: float  # ECU time since power-up


@dataclass(frozen=True, slots=True)
class Debounce:
    fail_s: float = 0.0  # continuous failing time
    pass_s: float = 0.0  # continuous passing time
    active: bool = False  # confirmed and not yet healed


def debounce(d: Debounce, *, failing: bool, dt_s: float, confirm_s: float) -> Debounce:
    """One step of a confirm/heal debounce; the opposite timer restarts on every sample."""
    if failing:
        fail_s = d.fail_s + dt_s
        return Debounce(fail_s=fail_s, active=d.active or fail_s >= confirm_s)
    pass_s = d.pass_s + dt_s
    return Debounce(pass_s=pass_s, active=d.active and pass_s < HEAL_S)


def circuit_checks(volts: float, *, low: str, high: str) -> dict[str, bool]:
    """Circuit low/high on the ADC-quantized volts, independent of the sensor transfer curve."""
    return {low: volts < CIRCUIT_LOW_V, high: volts >= CIRCUIT_HIGH_V}


def lambda_checks(lambda_v: float, trim: float) -> dict[str, bool]:
    """Checks that only make sense with the lambda loop closed; skip them otherwise.

    ``trim`` is the total fuel correction, short-term x long-term.
    """
    lo, hi = LAMBDA_STUCK_V
    return {
        P0134: lo <= lambda_v <= hi,
        P0171: trim >= 1.0 + fuel_ignition.TRIM_LIMIT,
        P0172: trim <= 1.0 - fuel_ignition.TRIM_LIMIT,
    }


def battery_checks(volts: float, *, running: bool) -> dict[str, bool]:
    """Supply voltage checks; low is only tested running, since cranking sags by design."""
    checks = {P0563: volts > BATTERY_HIGH_V}
    if running:
        checks[P0562] = volts < BATTERY_LOW_V
    return checks


class Diagnostics:
    """Debounce state per code and the stored codes with their freeze frames."""

    __slots__ = ("_debounce", "_frames")

    def __init__(self) -> None:
        self._debounce: dict[str, Debounce] = {}
        self._frames: dict[str, FreezeFrame] = {}  # insertion order = confirmation order

    def step(self, dt_s: float, failing: Mapping[str, bool], frame: FreezeFrame) -> None:
        """Run the checks evaluated this step; codes absent from ``failing`` are untested."""
        if not dt_s > 0.0:
            raise ValueError(f"dt_s={dt_s} must be > 0")
        for code, failed in failing.items():
            if code not in CONFIRM_S:
                raise ValueError(f"unknown DTC {code}")
            prev = self._debounce.get(code, Debounce())
            now = debounce(prev, failing=failed, dt_s=dt_s, confirm_s=CONFIRM_S[code])
            self._debounce[code] = now
            if now.active and not prev.active:
                self._frames.setdefault(code, frame)

    @property
    def active(self) -> tuple[str, ...]:
        return tuple(c for c in CONFIRM_S if c in self._debounce and self._debounce[c].active)

    @property
    def stored(self) -> tuple[str, ...]:
        return tuple(self._frames)

    @property
    def mil_on(self) -> bool:
        return bool(self.active)

    def freeze_frame(self, code: str) -> FreezeFrame | None:
        return self._frames.get(code)

    def clear(self) -> None:
        """Scan-tool clear: forget stored codes, frames and debounce progress."""
        self._debounce.clear()
        self._frames.clear()
