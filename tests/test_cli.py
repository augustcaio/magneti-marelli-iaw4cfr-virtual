import csv
import io

import pytest

from iaw4cfr import pinout
from iaw4cfr.cli import COLUMNS, main
from iaw4cfr.simulator import SCENARIOS


@pytest.mark.parametrize("name", list(SCENARIOS))
def test_every_scenario_runs(name: str, capsys: pytest.CaptureFixture[str]) -> None:
    assert main(["cenario", name, "--duracao", "3", "--intervalo", "1"]) == 0
    out = capsys.readouterr().out.splitlines()
    assert len(out) == 1 + 3 + 1  # header, rows, summary
    assert out[-1].startswith("Resumo:")


def test_csv_parses_with_header(capsys: pytest.CaptureFixture[str]) -> None:
    assert main(["cenario", "falha-sensor", "--formato", "csv", "--intervalo", "0.5"]) == 0
    captured = capsys.readouterr()
    rows = list(csv.reader(io.StringIO(captured.out)))
    assert tuple(rows[0]) == COLUMNS
    assert len(rows) == 1 + 24
    assert all(len(r) == len(COLUMNS) for r in rows)
    assert rows[-1][COLUMNS.index("DTCs")] == "P0108"
    assert "P0108" in captured.err  # summary off stdout


def test_ambient_and_tempo_real(capsys: pytest.CaptureFixture[str]) -> None:
    assert main(["cenario", "partida", "--duracao", "0.05", "--ambiente", "5", "--tempo-real"]) == 0
    assert "  5.0" in capsys.readouterr().out


def test_pinos_lists_all(capsys: pytest.CaptureFixture[str]) -> None:
    assert main(["pinos"]) == 0
    lines = capsys.readouterr().out.splitlines()[1:]
    assert [int(line.split()[0]) for line in lines] == sorted(pinout.PINS)


def test_cenarios_lists_all(capsys: pytest.CaptureFixture[str]) -> None:
    assert main(["cenarios"]) == 0
    out = capsys.readouterr().out
    assert all(name in out for name in SCENARIOS)


@pytest.mark.parametrize(
    "argv",
    [
        ["cenario", "nada"],
        ["cenario", "partida", "--intervalo", "0"],
        ["cenario", "partida", "--duracao", "abc"],
        ["cenario", "partida", "--ambiente", "500"],
        ["cenario", "partida", "--formato", "json"],
        [],
    ],
)
def test_usage_errors_exit_2(argv: list[str], capsys: pytest.CaptureFixture[str]) -> None:
    with pytest.raises(SystemExit) as exc:
        main(argv)
    assert exc.value.code == 2
    assert "Traceback" not in capsys.readouterr().err
