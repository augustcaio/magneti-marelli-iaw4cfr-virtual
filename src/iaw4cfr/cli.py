"""``iaw4cfr`` command: run vehicle scenarios with a live readout, list pins and scenarios.

User-facing text is Portuguese. Readout columns (table and CSV header), in order:
t (s), modo, rpm, MAP (kPa), água (°C), ar (°C), bateria (V), injeção (ms), avanço (°), trim,
etanol, imobilizador, DTCs, MIL.
"""

import argparse
import csv
import math
import sys
import threading
import time
from collections.abc import Callable

from iaw4cfr import obd_bridge, pinout, sensors
from iaw4cfr.ecu import EngineMode
from iaw4cfr.immobilizer import ImmoStatus
from iaw4cfr.simulator import DT_S, SCENARIOS, Snapshot, Vehicle, run

COLUMNS = (
    "t (s)",
    "modo",
    "rpm",
    "MAP (kPa)",
    "água (°C)",
    "ar (°C)",
    "bateria (V)",
    "injeção (ms)",
    "avanço (°)",
    "trim",
    "etanol",
    "imobilizador",
    "DTCs",
    "MIL",
)
WIDTHS = (7, 12, 5, 9, 9, 7, 11, 12, 10, 5, 6, 12, 11, 3)

MODE_PT = {
    EngineMode.OFF: "desligado",
    EngineMode.STOPPED: "parado",
    EngineMode.CRANK: "partida",
    EngineMode.IDLE: "marcha lenta",
    EngineMode.RUN: "carga",
    EngineMode.OVERRUN_CUT: "corte desac.",
    EngineMode.REV_LIMIT: "limitador",
}
IMMO_PT = {
    ImmoStatus.WAITING: "aguardando",
    ImmoStatus.AUTHORIZED: "liberado",
    ImmoStatus.DENIED: "negado",
}


def immo_label(vehicle: Vehicle) -> str:
    immo = vehicle.ecu.immobilizer
    if immo is None:
        return "ausente"
    return "bloqueado" if immo.locked_out else IMMO_PT[immo.status]


def row(snap: Snapshot, vehicle: Vehicle) -> list[str]:
    o = snap.ecu
    return [
        f"{snap.engine.time_s:.2f}",
        MODE_PT[o.mode],
        f"{o.rpm:.0f}",
        f"{o.map_kpa:.1f}",
        f"{o.coolant_c:.1f}",
        f"{o.air_temp_c:.1f}",
        f"{o.battery_v:.1f}",
        f"{o.injection_ms:.2f}",
        f"{o.advance_deg:.1f}",
        f"{o.fuel_trim:.3f}",
        f"{o.ethanol_frac:.0%}",
        immo_label(vehicle),
        " ".join(o.dtcs_active) or "-",
        "sim" if o.mil_on else "não",
    ]


def summary(snap: Snapshot, vehicle: Vehicle) -> str:
    o = snap.ecu
    frames = []
    for code in o.dtcs_stored:
        f = vehicle.ecu.freeze_frame(code)
        if f is not None:
            frames.append(
                f"{code} em t={f.time_s:.2f} s ({f.rpm:.0f} rpm, água {f.coolant_c:.1f} °C, "
                f"MAP {f.map_kpa:.1f} kPa, modo {MODE_PT[EngineMode(f.mode)]})"
            )
    return (
        f"Resumo: DTCs armazenados: {' '.join(o.dtcs_stored) or 'nenhum'}"
        f" | quadros congelados: {'; '.join(frames) or 'nenhum'}"
        f" | etanol aprendido: {o.ethanol_frac:.0%}"
        f" | ventoinha: {'ligada' if o.actuators.fan_low else 'desligada'}"
    )


def _number(check: Callable[[float], bool], rule: str) -> Callable[[str], float]:
    def parse(text: str) -> float:
        try:
            value = float(text)
        except ValueError:
            raise argparse.ArgumentTypeError(f"'{text}' não é um número") from None
        if not (math.isfinite(value) and check(value)):
            raise argparse.ArgumentTypeError(f"{text} inválido: {rule}")
        return value

    return parse


def _host(text: str) -> str:
    # An empty host makes socketserver bind 0.0.0.0, exposing the adapter on every interface.
    if not text.strip():
        raise argparse.ArgumentTypeError("endereço vazio; use 127.0.0.1 ou 0.0.0.0 explicitamente")
    return text


AMBIENT_RANGE_C = sensors.AIR_TEMP_RANGE_C  # outside the sensor span the readings clamp


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="iaw4cfr", description="ECU virtual Magneti Marelli IAW 4CFR (Fiesta Rocam 1.0 Flex)"
    )
    sub = parser.add_subparsers(dest="comando", required=True, metavar="comando")
    cen = sub.add_parser(
        "cenario",
        help="executa um cenário e mostra as leituras",
        description="Executa um cenário da simulação motor <-> ECU. Colunas: "
        + ", ".join(COLUMNS)
        + ".",
    )
    cen.add_argument("nome", choices=SCENARIOS, help="nome do cenário (veja 'iaw4cfr cenarios')")
    cen.add_argument(
        "--intervalo",
        type=_number(lambda v: v > 0.0, "deve ser > 0"),
        default=1.0,
        help="período entre linhas, em segundos simulados (padrão 1.0)",
    )
    cen.add_argument(
        "--duracao",
        type=_number(lambda v: v > 0.0, "deve ser > 0"),
        help="duração total em segundos simulados (padrão: a do cenário)",
    )
    cen.add_argument(
        "--formato", choices=("tabela", "csv"), default="tabela", help="saída (padrão tabela)"
    )
    cen.add_argument("--tempo-real", action="store_true", help="acompanha o relógio de parede")
    lo, hi = AMBIENT_RANGE_C
    cen.add_argument(
        "--ambiente",
        type=_number(lambda v: lo <= v <= hi, f"deve estar entre {lo:g} e {hi:g} °C"),
        default=25.0,
        help="temperatura ambiente em °C (padrão 25)",
    )
    obd = sub.add_parser(
        "obd",
        help="adaptador ELM327 virtual via TCP para apps OBD-II (RealDash, Torque)",
        description="Simula o veículo em tempo real e responde como um adaptador ELM327 v1.5 "
        "Wi-Fi (comandos AT e modos OBD-II 01, 03, 04 e 22). No emulador Android use o "
        "endereço 10.0.2.2.",
    )
    obd.add_argument(
        "--host",
        type=_host,
        default=obd_bridge.DEFAULT_HOST,
        help="endereço de escuta (padrão 127.0.0.1; 0.0.0.0 expõe em todas as interfaces)",
    )
    obd.add_argument(
        "--porta",
        type=_number(lambda v: v.is_integer() and 1 <= v <= 65535, "inteiro entre 1 e 65535"),
        default=float(obd_bridge.DEFAULT_PORT),
        help=f"porta TCP (padrão {obd_bridge.DEFAULT_PORT})",
    )
    obd.add_argument(
        "--cenario",
        choices=SCENARIOS,
        help="executa as fases deste cenário e mantém a última (padrão: marcha lenta quente)",
    )
    obd.add_argument(
        "--ambiente",
        type=_number(lambda v: lo <= v <= hi, f"deve estar entre {lo:g} e {hi:g} °C"),
        default=25.0,
        help="temperatura ambiente em °C (padrão 25)",
    )
    sub.add_parser("cenarios", help="lista os cenários disponíveis")
    sub.add_parser("pinos", help="mostra a pinagem do conector da ECU")
    return parser


def run_scenario(args: argparse.Namespace) -> None:
    scenario = SCENARIOS[args.nome]
    vehicle = scenario.vehicle(ambient_c=args.ambiente)
    total_steps = round((args.duracao or scenario.duration_s) / DT_S)
    every = max(1, round(args.intervalo / DT_S))
    table = args.formato == "tabela"
    writer = csv.writer(sys.stdout)
    if table:
        print("  ".join(c.rjust(w) for c, w in zip(COLUMNS, WIDTHS, strict=True)))
    else:
        writer.writerow(COLUMNS)
    start = time.monotonic()
    snap = None
    for i, snap in enumerate(run(vehicle, scenario.phases, duration_s=args.duracao), 1):
        if i % every and i != total_steps:
            continue
        cells = row(snap, vehicle)
        if table:
            print("  ".join(c.rjust(w) for c, w in zip(cells, WIDTHS, strict=True)))
        else:
            writer.writerow(cells)
        if args.tempo_real:
            sys.stdout.flush()
            time.sleep(max(0.0, start + snap.engine.time_s - time.monotonic()))
    if snap is not None:
        # CSV mode keeps stdout parseable: the summary goes to stderr.
        print(summary(snap, vehicle), file=sys.stdout if table else sys.stderr)


def run_obd(args: argparse.Namespace) -> int:
    if args.cenario is None:
        vehicle = Vehicle(ambient_c=args.ambiente)
        vehicle.warm()
        phases = obd_bridge.WARM_IDLE
    else:
        scenario = SCENARIOS[args.cenario]
        vehicle, phases = scenario.vehicle(ambient_c=args.ambiente), scenario.phases
    try:
        bridge = obd_bridge.ObdBridge(vehicle, phases, host=args.host, port=int(args.porta))
    except OSError as e:
        print(
            f"erro: não foi possível escutar em {args.host}:{args.porta:.0f}: {e}", file=sys.stderr
        )
        return 1
    with bridge:
        host, port = bridge.address
        print(f"ELM327 virtual escutando em {host}:{port} (Ctrl+C para sair)", flush=True)
        threading.Event().wait()
    return 0


def list_scenarios() -> None:
    width = max(map(len, SCENARIOS))
    for name, sc in SCENARIOS.items():
        print(f"{name:<{width}}  {sc.duration_s:6.1f} s  {sc.description}")


def list_pins() -> None:
    pins = sorted(pinout.PINS.values(), key=lambda p: p.number)
    fw = max(len(p.function) for p in pins)
    print(f"{'pino':>4}  {'função':<{fw}}  {'direção':<7}  {'tipo':<9}  {'cor':<7}  nota")
    for p in pins:
        print(
            f"{p.number:>4}  {p.function:<{fw}}  {p.direction.value:<7}  {p.kind.value:<9}  "
            f"{p.wire_color or '-':<7}  {p.note or ''}".rstrip()
        )


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    try:
        if args.comando == "cenario":
            run_scenario(args)
        elif args.comando == "obd":
            return run_obd(args)
        elif args.comando == "cenarios":
            list_scenarios()
        else:
            list_pins()
    except KeyboardInterrupt:
        print("\ninterrompido", file=sys.stderr)
        return 130
    return 0


if __name__ == "__main__":
    sys.exit(main())
