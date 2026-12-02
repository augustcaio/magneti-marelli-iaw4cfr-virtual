"""80-pin ECU connector of the IAW 4CFR (Ford Fiesta 1.0 Flex).

Source: Ciclo Engenharia, Diag vol. 13 - Flex 1. Functions from the pin tables (pp. 188-189),
wire colors from the schematics (pp. 186-187). Colors use the source codes (PT/AM = preto/amarelo).
"""

from collections.abc import Mapping
from dataclasses import dataclass
from enum import Enum
from types import MappingProxyType


class Direction(Enum):
    INPUT = "input"
    OUTPUT = "output"
    POWER = "power"
    GROUND = "ground"
    BUS = "bus"


class SignalKind(Enum):
    ANALOG = "analog"
    DIGITAL = "digital"
    FREQUENCY = "frequency"
    SWITCH = "switch"
    LOAD = "load"  # driven actuator or relay coil
    POWER = "power"
    GROUND = "ground"
    CAN = "can"


@dataclass(frozen=True, slots=True)
class Pin:
    number: int
    function: str
    direction: Direction
    kind: SignalKind
    wire_color: str | None
    source_page: int
    note: str | None = None


PIN_COUNT = 80

_I, _O, _P, _G, _B = Direction
_AN, _DG, _FQ, _SW, _LD, _PW, _GN, _CN = SignalKind

_AC_ONLY = "Só com A/C (p. 187); aplicação ao Fiesta 1.0 não confirmada"
_REF_5V = "Marcado '+' no esquema (p. 186): provável alimentação 5 V do sensor"

_PIN_LIST = (
    Pin(1, "Sonda lambda aquecida pino 1", _O, _LD, "PT/AM", 188),
    Pin(3, "Aterramento", _G, _GN, "PT/AM", 188),
    Pin(4, "Módulo transceptor com a antena para chave eletrônica pino 03", _B, _DG, "CZ/LR", 188),
    Pin(
        6,
        "CAN L / Painel de instrumentos pino 31 / Tomada de diagnose pino 14",
        _B,
        _CN,
        "AZ/VM",
        188,
    ),
    Pin(
        7,
        "CAN H / Painel de instrumentos pino 32 / Tomada de diagnose pino 6",
        _B,
        _CN,
        "CZ/VM",
        188,
    ),
    Pin(
        8,
        "Painel de instrumentos pino 12 (painel 2004) ou pino 21 (painel 2007)",
        _O,
        _DG,
        "BR/AZ",
        188,
        "Esquema rotula a linha 'Pressão do óleo'",
    ),
    Pin(9, "Sonda lambda aquecida pino 4", _G, _GN, "MR", 188),
    Pin(13, "Módulo transceptor com a antena para chave eletrônica pino 04", _B, _DG, "BR/VD", 188),
    Pin(
        14,
        "Relé R13 da alta velocidade do eletro ventilador pino 85",
        _O,
        _LD,
        "PT/BR",
        188,
        _AC_ONLY,
    ),
    Pin(15, "Relé R11 principal e da bomba de combustível pino 85", _O, _LD, "PT/AZ", 188),
    Pin(20, "Sonda lambda aquecida pino 3", _I, _AN, "BR", 188),
    Pin(27, "Aterramento", _G, _GN, "PT/AM", 188),
    Pin(28, "Aterramento", _G, _GN, "PT/AM", 188),
    Pin(29, "Linha 30 protegida pelo fusível F17i", _P, _PW, "LR/AM", 188),
    Pin(31, "Relé R06 inibidor de partida pino 85", _O, _LD, "PT/AM", 188),
    Pin(38, "Relé R10 de partida a frio pino 85", _O, _LD, "PT/AZ", 188),
    Pin(
        39, "Pressostato de duplo contato do sistema de AC pino 3", _I, _SW, "PT/VD", 188, _AC_ONLY
    ),
    Pin(
        40,
        "Relé R14 (sem A/C) ou R16 (com A/C) da baixa velocidade do eletro ventilador pino 85",
        _O,
        _LD,
        "PT/AZ",
        188,
    ),
    Pin(41, "Relé R14 de plena carga do compressor de ar pino 2", _O, _LD, "PT/AM", 188, _AC_ONLY),
    Pin(42, "Aquecimento elétrico da válvula termostática", _O, _LD, "BR/VD", 188),
    Pin(44, "Aterramento", _G, _GN, "PT", 188),
    Pin(47, "Positivo de bateria pós chave de ignição - Linha 15", _P, _PW, "VD/AM", 188),
    Pin(
        48, "Pressostato de duplo contato do sistema de AC pino 4", _I, _SW, "PT/LR", 188, _AC_ONLY
    ),
    Pin(
        49,
        "Sensor de nível de combustível do tanque de partida a frio pino 2",
        _I,
        _AN,
        "PT/LR",
        188,
    ),
    Pin(50, "Sensor de velocidade pino 2", _I, _FQ, "BR/AZ", 188),
    Pin(52, "Eletroválvula de purga do canister", _O, _LD, "PT/LR", 188),
    Pin(53, "Sensor de rotação e PMS pino 1", _I, _FQ, "BR/VM", 189),
    Pin(
        54,
        "Sensor de posição da borboleta pino 1 / Sensor de temperatura da água pino 2",
        _G,
        _GN,
        "MR/AM",
        189,
        "Duas linhas na tabela; esquema mostra retorno comum (pontilhado)",
    ),
    Pin(55, "Sensor de temperatura do ar pino 3", _I, _AN, "BR/VI", 189),
    Pin(56, "Sensor de detonação pino 2", _I, _AN, "BR/PT", 189),
    Pin(57, "Corretor de marcha-lenta pino 4", _O, _LD, "BR/VI", 189),
    Pin(58, "Corretor de marcha-lenta pino 1", _O, _LD, "BR/VD", 189),
    Pin(59, "Bobina de ignição pino 1", _O, _LD, "PT/LR", 189),
    Pin(60, "Sensor de posição da borboleta pino 3", _O, _PW, "AM", 189, _REF_5V),
    Pin(61, "Sensor de pressão absoluta e temperatura do ar pino 4", _G, _GN, "MR/BR", 189),
    Pin(62, "Sensor de temperatura da água pino 1", _I, _AN, "BR/VD", 189),
    Pin(63, "Sensor de detonação malha", _G, _GN, "BR", 189),
    Pin(64, "Corretor de marcha-lenta pino 3", _O, _LD, "BR/PT", 189),
    Pin(65, "Corretor de marcha-lenta pino 2", _O, _LD, "BR/AZ", 189),
    Pin(66, "Bobina de ignição pino 3", _O, _LD, "PT/VD", 189),
    Pin(67, "Sensor de rotação e PMS pino 2", _I, _FQ, "MR/VM", 189),
    Pin(68, "Sensor de pressão absoluta pino 2", _O, _PW, "AM/VD", 189, _REF_5V),
    Pin(
        70,
        "Sensor de detonação pino 1",
        _I,
        _AN,
        "MR/AM",
        189,
        "Tabela p. 189 diz 56 (repetido); esquema p. 186 liga ao 70",
    ),
    Pin(71, "Eletroinjetor 1", _O, _LD, "PT/BR", 189),
    Pin(72, "Eletroinjetor 4", _O, _LD, "PT/LR", 189),
    Pin(74, "Interruptor de pressão do óleo do motor", _I, _SW, "PT/VD", 189),
    Pin(75, "Sensor de pressão absoluta pino 1", _I, _AN, "BR/VD", 189),
    Pin(76, "Sensor de posição da borboleta pino 2", _I, _AN, "BR", 189),
    Pin(77, "Sensor de rotação e PMS malha", _G, _GN, "BR", 189),
    Pin(78, "Eletroinjetor 3", _O, _LD, "PT/AZ", 189),
    Pin(79, "Eletroinjetor 2", _O, _LD, "PT/AM", 189),
)

PINS: Mapping[int, Pin] = MappingProxyType({p.number: p for p in _PIN_LIST})


def pin(number: int) -> Pin:
    """Return the pin; ValueError if outside 1..80, KeyError if the diagram does not use it."""
    if not 1 <= number <= PIN_COUNT:
        raise ValueError(f"pin {number} outside 1..{PIN_COUNT}")
    return PINS[number]
