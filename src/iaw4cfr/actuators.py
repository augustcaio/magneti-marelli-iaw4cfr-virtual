"""Output stage: turns ECU decisions into one command per driven connector pin.

Pure functions plus one frozen state (pump prime timer, fan hysteresis, idle air stepper).
Takes engine-phase flags instead of ``ecu.EngineMode`` so ``ecu`` can import this module.
Source: pin functions pp. 188-189 (``iaw4cfr.pinout``), resistances p. 190, wasted-spark
coil towers "1-4"/"2-3" on the schematic p. 186. Thresholds are ``shortcut:`` unless an
external guide is cited (not verified on the car). Electrical drive timing (microsecond
injector/coil edges) is not modeled.
"""

from dataclasses import dataclass
from typing import Final

# --- Resistances (p. 190) ----------------------------------------------------------------
IAC_COIL_RESISTANCE_OHM: Final = (45.0, 50.0)  # p. 190, pins 58-65 and 57-64
PURGE_RESISTANCE_OHM: Final = (54.0, 66.0)  # p. 190, pin 52 to fuse 29
LAMBDA_HEATER_RESISTANCE_OHM: Final = (3.5, 5.0)  # p. 190, pins 01-29

# --- Pins (pp. 188-189) ------------------------------------------------------------------
INJECTOR_PINS: Final = (71, 79, 78, 72)  # cylinders 1..4, p. 189
COIL_PINS: Final = (59, 66)  # coil pin 1 / pin 3, p. 189
COIL_PAIRS: Final = ((1, 4), (2, 3))  # wasted-spark towers per COIL_PINS entry, p. 186
IAC_PINS: Final = (58, 65, 64, 57)  # stepper pins 1..4, p. 189
MAIN_RELAY_PIN: Final = 15  # R11 main relay + fuel pump, p. 188
STARTER_INHIBIT_PIN: Final = 31  # R06, p. 188
COLD_START_PIN: Final = 38  # R10, flex auxiliary gasoline tank, p. 188
FAN_LOW_PIN: Final = 40  # R14/R16, p. 188
FAN_HIGH_PIN: Final = 14  # R13, p. 188 (A/C cars only per the source)
AC_COMPRESSOR_PIN: Final = 41  # R14, p. 188 (A/C cars only per the source)
PURGE_PIN: Final = 52  # p. 188
LAMBDA_HEATER_PIN: Final = 1  # p. 188

# --- Injection and spark -----------------------------------------------------------------
FIRING_ORDER: Final = (1, 2, 4, 3)  # shortcut: usual inline-4 order, not in source
DWELL_MS: Final = 3.0  # shortcut: fixed dwell for a 0.9-1.3 ohm primary; add a battery-V table

# --- Relays and loads --------------------------------------------------------------------
PUMP_PRIME_S: Final = 2.0  # shortcut: typical key-on prime, not in source
COLD_START_ETHANOL_FRAC: Final = 0.7  # shortcut: auxiliary gasoline only on high ethanol
# At or below this counts as cold. guia externo (Ford/Ciclo/telemetria), não verificado no carro
COLD_START_COOLANT_C: Final = 18.0
# Fan thresholds: guia externo (Ford/Ciclo/telemetria), não verificado no carro
FAN_LOW_ON_C: Final = 100.0
FAN_LOW_OFF_C: Final = 95.0
FAN_HIGH_ON_C: Final = 105.0
FAN_HIGH_OFF_C: Final = 101.0
# Compressor cut at or above this throttle.
# guia externo (Ford/Ciclo/telemetria), não verificado no carro
AC_WOT_PCT: Final = 85.0
# shortcut: no hysteresis on the hot cut; add one if the clutch chatters at the edge.
AC_CUT_COOLANT_C: Final = 108.0  # guia externo (Ford/Ciclo/telemetria), não verificado no carro
PURGE_DUTY_PCT: Final = 30.0  # shortcut: fixed duty; real ECUs map it on load and trim

# --- Idle air control stepper (bipolar, 2 coils: 58-65 and 57-64, p. 190) --------------
IAC_MAX_STEPS: Final = 200  # shortcut: travel assumed, not in source
IAC_PARK_STEPS: Final = 120  # shortcut: key-off pre-position for the next start, assumed
IAC_KI_STEPS_PER_RPM_S: Final = 0.05  # shortcut: integrator gain assumed
# Idle targets. guia externo (Ford/Ciclo/telemetria), não verificado no carro
IDLE_TARGET_RPM: Final = 850.0  # guide: 830-880 rpm
IDLE_TARGET_AC_RPM: Final = 940.0  # guide: 920-980 rpm with the compressor engaged
# Full-step sequence as levels on stepper pins 1..4: coil A = pins 1/2, coil B = pins 4/3.
IAC_PHASES: Final = (
    (True, False, False, True),  # A+ B+
    (False, True, False, True),  # A- B+
    (False, True, True, False),  # A- B-
    (True, False, True, False),  # A+ B-
)
IAC_OFF: Final = (False, False, False, False)  # key off: both coils de-energized


@dataclass(frozen=True, slots=True)
class ActuatorCommands:
    injector_ms: tuple[float, float, float, float]  # cylinders 1..4, 0 without combustion
    # shortcut: simultaneous (all four together) while cranking, sequential in FIRING_ORDER
    # once running; no phase-angle model.
    injection_sequential: bool
    coil_dwell_ms: tuple[float, float]  # per COIL_PAIRS entry, 0 without combustion
    coil_advance_deg: tuple[float, float]  # deg BTDC per pair; wasted spark shares it
    iac_steps: int  # target position, 0 closed .. IAC_MAX_STEPS
    iac_phase: tuple[bool, bool, bool, bool]  # coil levels on pins 1..4, all off at key off
    main_relay: bool  # also runs the fuel pump (R11)
    starter_inhibit: bool  # shortcut: energized = cranking blocked; confirm R06 polarity
    cold_start: bool
    fan_low: bool
    fan_high: bool
    ac_compressor: bool
    purge_pct: float
    lambda_heater: bool

    def by_pin(self) -> dict[int, float | bool]:
        """Every command keyed by its ECU connector pin."""
        return {
            **dict(zip(INJECTOR_PINS, self.injector_ms, strict=True)),
            **dict(zip(COIL_PINS, self.coil_dwell_ms, strict=True)),
            **dict(zip(IAC_PINS, self.iac_phase, strict=True)),
            MAIN_RELAY_PIN: self.main_relay,
            STARTER_INHIBIT_PIN: self.starter_inhibit,
            COLD_START_PIN: self.cold_start,
            FAN_LOW_PIN: self.fan_low,
            FAN_HIGH_PIN: self.fan_high,
            AC_COMPRESSOR_PIN: self.ac_compressor,
            PURGE_PIN: self.purge_pct,
            LAMBDA_HEATER_PIN: self.lambda_heater,
        }


@dataclass(frozen=True, slots=True)
class ActuatorState:
    ignition_on: bool = False
    prime_left_s: float = 0.0
    fan_low: bool = False
    fan_high: bool = False
    iac_steps: float = float(IAC_PARK_STEPS)


def hysteresis(prev: bool, value: float, *, on: float, off: float) -> bool:
    """On at or above ``on``, off at or below ``off``, else hold ``prev``."""
    if value >= on:
        return True
    if value <= off:
        return False
    return prev


def iac_phase(steps: int) -> tuple[bool, bool, bool, bool]:
    a, b, c, d = IAC_PHASES[steps % len(IAC_PHASES)]
    return a, b, c, d


def actuator_step(
    state: ActuatorState,
    dt_s: float,
    *,
    ignition_on: bool,
    cranking: bool,
    running: bool,  # fired and above crank: IDLE, RUN, OVERRUN_CUT, REV_LIMIT
    idle: bool,
    rpm: float,
    coolant_c: float,
    throttle_pct: float,
    ethanol_frac: float,
    closed_loop: bool,
    combustion: bool,
    injection_ms: float,
    advance_deg: float,
    ac_request: bool = False,
    start_allowed: bool = True,  # seam for the immobilizer: False keeps the starter blocked
) -> tuple[ActuatorState, ActuatorCommands]:
    if not dt_s > 0.0:
        raise ValueError(f"dt_s={dt_s} must be > 0")
    key_on_edge = ignition_on and not state.ignition_on
    prime_left_s = PUMP_PRIME_S if key_on_edge else max(0.0, state.prime_left_s - dt_s)
    ac_compressor = (
        ac_request
        and ignition_on
        and running
        and throttle_pct < AC_WOT_PCT
        and coolant_c < AC_CUT_COOLANT_C
    )
    iac = state.iac_steps
    if not ignition_on:
        iac = float(IAC_PARK_STEPS)
    elif idle:
        target = IDLE_TARGET_AC_RPM if ac_compressor else IDLE_TARGET_RPM
        iac += IAC_KI_STEPS_PER_RPM_S * (target - rpm) * dt_s
    state = ActuatorState(
        ignition_on=ignition_on,
        prime_left_s=prime_left_s if ignition_on else 0.0,
        fan_low=ignition_on
        and hysteresis(state.fan_low, coolant_c, on=FAN_LOW_ON_C, off=FAN_LOW_OFF_C),
        fan_high=ignition_on
        and hysteresis(state.fan_high, coolant_c, on=FAN_HIGH_ON_C, off=FAN_HIGH_OFF_C),
        iac_steps=min(max(iac, 0.0), float(IAC_MAX_STEPS)),
    )
    # Key off forces every output off; the stepper keeps its parked position, coils dead.
    running = running and ignition_on
    cranking = cranking and ignition_on
    combustion = combustion and ignition_on
    steps = round(state.iac_steps)
    pulse_ms = injection_ms if combustion else 0.0
    dwell_ms = DWELL_MS if combustion else 0.0
    return state, ActuatorCommands(
        injector_ms=(pulse_ms, pulse_ms, pulse_ms, pulse_ms),
        injection_sequential=not cranking,
        coil_dwell_ms=(dwell_ms, dwell_ms),
        coil_advance_deg=(advance_deg, advance_deg),
        iac_steps=steps,
        iac_phase=iac_phase(steps) if ignition_on else IAC_OFF,
        # Safety: after the prime the pump runs only while the engine turns.
        main_relay=cranking or running or state.prime_left_s > 0.0,
        starter_inhibit=ignition_on and (running or not start_allowed),
        cold_start=cranking
        and ethanol_frac >= COLD_START_ETHANOL_FRAC
        and coolant_c <= COLD_START_COOLANT_C,
        fan_low=state.fan_low or (ac_request and ignition_on),
        fan_high=state.fan_high,
        ac_compressor=ac_compressor,
        purge_pct=PURGE_DUTY_PCT if closed_loop and ignition_on else 0.0,
        lambda_heater=running,
    )
