"""Full vehicle rig: the ``Engine`` model wired to the ``Ecu`` in closed loop, plus scenarios.

The rig owns what sits between the two: the true tank blend (lambda comes from the fuel
actually injected), the exhaust transport delay to the lambda sensor, the key transponder
answering the ECU's challenge, the driver (key, starter, throttle, A/C) and sensor fault
injection. Deterministic: time advances only through ``Vehicle.step`` and the immobilizer
challenges come from a seeded RNG.
"""

import dataclasses
import random
from collections import deque
from collections.abc import Iterator, Mapping
from dataclasses import dataclass
from enum import Enum
from types import MappingProxyType
from typing import Final

from iaw4cfr import ecu, engine
from iaw4cfr import fuel_ignition as fi
from iaw4cfr.immobilizer import Immobilizer, Transponder

DT_S: Final = 0.01
# The engine's lambda has no transport delay; without one the PI P-jump locks into a
# 2-step cycle that can sit off stoich. Port-to-sensor delay ~0.1 s is typical at idle.
EXHAUST_DELAY_S: Final = 0.1
# Post-cat (sensor 2) model: a lit catalyst stores oxygen, so the downstream sensor sits
# steady a bit rich of the switch point and only echoes sensor 1 through a slow lag.
CAT_LIGHT_OFF_C: Final = fi.CLOSED_LOOP_COOLANT_C  # shortcut: coolant stands in for cat temp
POSTCAT_V: Final = 0.65  # shortcut: typical healthy-cat downstream level, assumed
POSTCAT_ECHO: Final = 0.1  # shortcut: share of sensor 1 swing passed through, assumed
POSTCAT_TAU_S: Final = 2.0  # shortcut: oxygen storage lag, assumed
BARO_KPA: Final = 100.0  # shortcut: sea level; expose it if altitude scenarios appear

# Simulation-only key material: the real transponder secrets are not in source.
KEY_ID: Final = b"\x4c\xf1"
KEY_SECRET: Final = bytes(range(16))
WRONG_SECRET: Final = bytes(range(16, 32))

SENSORS: Final = (ecu.SENSOR_AIR_TEMP, ecu.SENSOR_COOLANT, ecu.SENSOR_MAP)


class Fault(Enum):
    """Sensor signal wire fault, as the volts the ECU sees."""

    SHORT = 0.0  # shorted to ground
    OPEN = 5.0  # open circuit, pulled up to the 5 V reference


@dataclass(frozen=True, slots=True)
class Snapshot:
    engine: engine.EngineState
    ecu: ecu.EcuOutputs
    lambda_v: float  # O2 sensor volts sent to the ECU this step (before its ADC)
    lambda2_v: float  # post-cat O2 sensor volts (bank 1 sensor 2), monitoring only


class Vehicle:
    """Engine + ECU + driver. Set the driver attributes, then call ``step``."""

    def __init__(
        self,
        *,
        ambient_c: float = 25.0,
        tank_ethanol: float = 0.0,
        ecu_ethanol: float = 0.0,
        immobilizer: bool = False,
        valid_key: bool = True,
        seed: int = 0,
    ) -> None:
        fi.stoich_afr(tank_ethanol)  # validates the range
        self.engine = engine.Engine(ambient_c=ambient_c, baro_kpa=BARO_KPA)
        immo = None
        if immobilizer:
            immo = Immobilizer({KEY_ID: KEY_SECRET}, random.Random(seed).randbytes)
        self.ecu = ecu.Ecu(ethanol_frac=ecu_ethanol, immobilizer=immo)
        self.key = Transponder(KEY_ID, KEY_SECRET if valid_key else WRONG_SECRET)
        self.tank_ethanol = tank_ethanol
        self.key_on = False
        self.starter = False
        self.throttle_pct = 0.0
        self.ac_on = False
        self.fault: tuple[str, Fault] | None = None
        # (release time, lambda) pairs in flight from the port to the sensor.
        self._exhaust: deque[tuple[float, float]] = deque()
        self._lambda_at_sensor = engine.LAMBDA_NO_COMBUSTION
        self._lambda2_v = 0.0
        self._last: ecu.EcuOutputs | None = None

    def warm(self) -> None:
        """Hot restart: coolant already at thermostat temperature."""
        self.engine.state = dataclasses.replace(self.engine.state, coolant_c=engine.THERMOSTAT_C)

    def inject_fault(self, sensor: str, fault: Fault) -> None:
        if sensor not in SENSORS:
            raise ValueError(f"sensor={sensor!r} not in {SENSORS}")
        self.fault = (sensor, fault)

    def clear_fault(self) -> None:
        self.fault = None

    def _lambda_actual(self, s: engine.EngineState, pulse_ms: float) -> float:
        fuel = fi.injected_fuel_mg(pulse_ms)
        if fuel <= 0.0:
            return 1.0  # no fuel: engine ignores lambda_cmd when not firing
        air = fi.air_mass_mg(s.map_kpa, s.intake_air_c, s.rpm)
        return air / fuel / fi.stoich_afr(self.tank_ethanol)

    def step(self, dt_s: float = DT_S) -> Snapshot:
        s = self.engine.state
        volts = engine.sensor_voltages(s)
        if self.fault is not None:
            volts[f"{self.fault[0]}_v"] = self.fault[1].value
        self._exhaust.append((s.time_s + EXHAUST_DELAY_S, s.lambda_actual))
        while self._exhaust and self._exhaust[0][0] <= s.time_s + 1e-9:
            self._lambda_at_sensor = self._exhaust.popleft()[1]
        last = self._last
        challenge = last.immo_challenge if last is not None else None
        response = None
        lambda_v = engine.lambda_voltage(self._lambda_at_sensor, sensor_ready=True)
        lit = (
            s.coolant_c >= CAT_LIGHT_OFF_C and self._lambda_at_sensor < engine.LAMBDA_NO_COMBUSTION
        )
        target = engine.LAMBDA_LEAN_V  # cold cat or no exhaust gas: reads lean
        if lit:
            target = POSTCAT_V + POSTCAT_ECHO * (lambda_v - fi.LAMBDA_SWITCH_V)
        self._lambda2_v += (target - self._lambda2_v) * min(dt_s / POSTCAT_TAU_S, 1.0)
        if self.key_on and challenge is not None:
            response = (self.key.key_id, self.key.respond(challenge))
        out = self.ecu.step(
            dt_s,
            ecu.EcuInputs(
                ignition_on=self.key_on,
                air_temp_v=volts["air_temp_v"],
                coolant_v=volts["coolant_v"],
                map_v=volts["map_v"],
                ckp_frequency_hz=engine.ckp_frequency_hz(s.rpm),
                throttle_pct=self.throttle_pct,
                lambda_v=lambda_v,
                vss_frequency_hz=engine.vss_frequency_hz(s.vehicle_speed_kmh),
                ac_request=self.ac_on,
                immo_response=response,
                battery_v=s.battery_v,
            ),
        )
        # The starter relay only pulls in with the key on and R06 not inhibiting.
        cranking = self.key_on and self.starter and not out.actuators.starter_inhibit
        state = self.engine.step(
            dt_s,
            throttle_pct=self.throttle_pct,
            starter_on=cranking,
            combustion=out.combustion,
            lambda_cmd=self._lambda_actual(s, out.injection_ms),
            fan_on=out.actuators.fan_low or out.actuators.fan_high,
            iac_steps=out.actuators.iac_steps,
            ac_load=out.actuators.ac_compressor,
        )
        self._last = out
        return Snapshot(state, out, lambda_v, self._lambda2_v)


@dataclass(frozen=True, slots=True)
class Phase:
    """Driver inputs held for ``duration_s``; tank and fault changes apply at its start.

    ``fault`` is scoped to the phase: ``None`` clears any fault left by the previous one.
    """

    duration_s: float
    key_on: bool = True
    starter: bool = False
    throttle_pct: float = 0.0
    ac_on: bool = False
    tank_ethanol: float | None = None
    fault: tuple[str, Fault] | None = None


@dataclass(frozen=True, slots=True)
class Scenario:
    description: str  # Portuguese, shown by the CLI
    phases: tuple[Phase, ...]
    warm: bool = False
    immobilizer: bool = False
    valid_key: bool = True
    tank_ethanol: float = 0.0

    @property
    def duration_s(self) -> float:
        return sum(p.duration_s for p in self.phases)

    def vehicle(self, *, ambient_c: float = 25.0, seed: int = 0) -> Vehicle:
        v = Vehicle(
            ambient_c=ambient_c,
            tank_ethanol=self.tank_ethanol,
            immobilizer=self.immobilizer,
            valid_key=self.valid_key,
            seed=seed,
        )
        if self.warm:
            v.warm()
        return v


def run(
    vehicle: Vehicle,
    phases: tuple[Phase, ...],
    *,
    duration_s: float | None = None,
    dt_s: float = DT_S,
) -> Iterator[Snapshot]:
    """Play ``phases``; ``duration_s`` cuts them short or holds the last phase longer."""
    total = sum(p.duration_s for p in phases) if duration_s is None else duration_s
    steps_left = round(total / dt_s)
    for i, p in enumerate(phases):
        vehicle.key_on, vehicle.starter = p.key_on, p.starter
        vehicle.throttle_pct, vehicle.ac_on = p.throttle_pct, p.ac_on
        if p.tank_ethanol is not None:
            fi.stoich_afr(p.tank_ethanol)  # validates the range
            vehicle.tank_ethanol = p.tank_ethanol
        if p.fault is None:
            vehicle.clear_fault()
        else:
            vehicle.inject_fault(*p.fault)
        n = steps_left if i == len(phases) - 1 else min(steps_left, round(p.duration_s / dt_s))
        for _ in range(n):
            yield vehicle.step(dt_s)
        steps_left -= n


_KEY_ON = Phase(0.5)
_CRANK = Phase(1.5, starter=True)
_KEY_OFF = Phase(0.5, key_on=False)

SCENARIOS: Mapping[str, Scenario] = MappingProxyType(
    {
        "partida": Scenario(
            "Partida a frio até a marcha lenta estabilizar",
            (_KEY_ON, _CRANK, Phase(28.0)),
        ),
        "aquecimento": Scenario(
            "Marcha lenta a frio sem A/C: passa do termostato, ventoinha liga a 100 °C "
            "e desliga a 95 °C",
            (_KEY_ON, _CRANK, Phase(618.0)),
        ),
        "flex": Scenario(
            "Troca de tanque gasolina -> etanol com aprendizado da mistura",
            (
                _KEY_ON,
                _CRANK,
                Phase(fi.LAMBDA_SENSOR_WARMUP_S + 5.0),
                Phase(120.0, tank_ethanol=1.0),
            ),
            warm=True,
        ),
        "falha-sensor": Scenario(
            "Circuito do MAP aberto em marcha lenta: P0108, MIL e quadro congelado",
            (_KEY_ON, _CRANK, Phase(5.0), Phase(5.0, fault=(ecu.SENSOR_MAP, Fault.OPEN))),
            warm=True,
        ),
        "chave-invalida": Scenario(
            "Imobilizador com chave errada: sem partida, P0513 e bloqueio após 3 tentativas",
            (*(_KEY_ON, _CRANK, _KEY_OFF) * 3, _KEY_ON, _CRANK),
            immobilizer=True,
            valid_key=False,
        ),
        "aceleracao": Scenario(
            "Lenta, acelerada rápida, corte na desaceleração, plena carga no limitador, desliga",
            (
                _KEY_ON,
                _CRANK,
                Phase(3.0),
                Phase(1.0, throttle_pct=30.0),
                Phase(3.0),
                Phase(2.0),
                Phase(4.0, throttle_pct=100.0),
                Phase(3.0, key_on=False),
            ),
            warm=True,
        ),
    }
)
