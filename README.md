# ECU Virtual: Magneti Marelli IAW 4CFR

ECU virtual que emula a Magneti Marelli IAW 4CFR do Ford Fiesta Rocam 1.0 Flex
2011 (com imobilizador), escrita em Python.

## Branches
A `main` tem só documentação e licença. O código fica em branches próprias,
que não compartilham arquivos com a `main`.

| Branch | Conteúdo | Estado |
|--------|----------|--------|
| `release/0.2.0` | **Versão 0.2.0** (tag `v0.2.0`): ponte OBD-II/RealDash, bateria, marcha lenta com A/C e calibração de referência; wheel na [release](https://github.com/augustcaio/magneti-marelli-iaw4cfr-virtual/releases/tag/v0.2.0) | estável |
| `release/0.1.0` | Versão 0.1.0 (tag `v0.1.0`): as nove features do roteiro inicial | anterior |
| `dev` | Pacote Python `iaw4cfr` (`src/`), testes e `pyproject.toml`; reúne as features incorporadas | em desenvolvimento |
| `feat/pinout` | Mapa das 80 vias do conector da ECU (sinal, direção, tipo) | incorporada na `dev` (#1) |
| `feat/sensors` | Modelos elétricos dos sensores analógicos (NTC ar/água, pressão absoluta, tabela da borboleta) e conversão AD | incorporada na `dev` (#2) |
| `feat/engine-model` | Modelo simplificado do Rocam 1.0 com relógio simulado; gera os sinais de rotação/PMS, sonda lambda, detonação e velocidade | incorporada na `dev` (#3) |
| `feat/ecu-core` | Laço principal, condicionamento das entradas e estados do motor (desligado, partida, marcha lenta, carga, corte) | incorporada na `dev` (#4) |
| `feat/fuel-ignition` | Tempo de injeção, avanço de ignição e adaptação flex pela sonda lambda | incorporada na `dev` (#5) |
| `feat/actuators` | Injetores, bobina, corretor de marcha lenta, cânister, eletroventiladores, bomba, A/C e partida a frio | incorporada na `dev` (#6) |
| `feat/immobilizer` | Emulação lógica do imobilizador (transponder) liberando a partida | incorporada na `dev` (#7) |
| `feat/diagnostics` | Detecção de falhas (circuito aberto, curto, plausibilidade) e memória de códigos | incorporada na `dev` (#8) |
| `feat/cli` | Linha de comando para rodar cenários e ver as leituras ao vivo | incorporada na `dev` (#9) |
| `fix/simulator-phase-faults` | Falha simulada vale só na sua fase (cenários de recuperação) | incorporada na `dev` (#10) |
| `feat/calibration` | Valores de referência do Rocam 1.0 Flex (guia externo, não verificado no carro) e água que passa da termostática com ventoinha atuando | incorporada na `dev` (#11) |
| `feat/battery` | Tensão da bateria/alternador, leitura pela ECU e DTCs P0562/P0563 | incorporada na `dev` (#12) |
| `feat/idle-control` | Motor reage ao corretor de marcha lenta; alvo 850 rpm, 940 rpm com A/C | incorporada na `dev` (#13) |
| `feat/obd-bridge` | ELM327 virtual por TCP para RealDash e apps OBD-II | incorporada na `dev` (#14) |
| `feat/obd-extended` | Sonda lambda 2 (pós-catalisador), PIDs 01 07 (LTFT) e 01 15, e modo 22 com dados da ECU (etanol, corretor, injeção, relés) | em revisão (não incorporada) |

Roteiro inicial concluído: as nove features estão na `dev`. Ordem de desenvolvimento: de cima para baixo. Cada feature nasce da `dev`, é
validada só por software (sem hardware nesta fase) e volta para a `dev` por
pull request.

## Desenvolvimento
Requer Python 3.11+. Os comandos usam `.venv/bin/` direto, então funcionam em
qualquer shell (bash, zsh, fish) sem ativar o venv.

    git switch dev
    python3 -m venv .venv
    .venv/bin/pip install -e ".[dev]"
    .venv/bin/pytest
    .venv/bin/ruff check .
    .venv/bin/ruff format --check .
    .venv/bin/mypy

Para usar a ECU virtual (na `dev`):

    .venv/bin/iaw4cfr cenarios               # lista os cenários
    .venv/bin/iaw4cfr cenario partida        # roda um cenário com leituras ao vivo
    .venv/bin/iaw4cfr pinos                  # tabela das vias do conector

### RealDash e apps OBD-II
`iaw4cfr obd` emula um adaptador ELM327 v1.5 por TCP (modos 01, 03, 04 e 22):

    .venv/bin/iaw4cfr obd                          # 127.0.0.1:35000, marcha lenta quente
    .venv/bin/iaw4cfr obd --cenario falha-sensor   # P0108 e luz de injeção no app

No RealDash: Garagem → Conexões → Adicionar → OBD2 → Wi-Fi/TCP, porta
`35000`, endereço `127.0.0.1` (RealDash no próprio Linux) ou `10.0.2.2`
(RealDash no emulador Android). Para um celular real na rede, use
`--host 0.0.0.0` **apenas em rede confiável**: como todo ELM327, não há
autenticação e qualquer máquina da rede pode ler os dados e apagar os códigos.

| Modo | Uso |
|------|-----|
| `01` | Dados ao vivo, um PID por pedido; `01 00` traz o mapa de PIDs suportados |
| `03` | Códigos de falha confirmados |
| `04` | Apaga os códigos e a luz de injeção |
| `22` | Dados estendidos da ECU, um DID por pedido (tabela abaixo) |

No modo 01, além dos PIDs da 0.2.0 (na `feat/obd-extended`):
- `01 07`: correção de longo prazo (LTFT), igual ao integral da malha lambda; o
  aprendizado flex puxa para 0 %.
- `01 15`: sonda lambda 2 (pós-catalisador), A × 0,005 V, B = `FF` (sem
  correção). Atraso de primeira ordem em torno de 0,65 V com o catalisador
  aceso (água ≥ 60 °C); 0,05 V frio ou desligado; estabiliza em ~6 s.

DIDs do modo 22 (pedido `22 F0 0x`). **Convenção deste projeto**: uma IAW 4CFR
real não responde estes DIDs.

| DID | Dado | Fórmula |
|-----|------|---------|
| `F001` | Teor de etanol aprendido | A % |
| `F002` | Corretor de marcha lenta | 256A + B passos |
| `F003` | Tempo de injeção | (256A + B) / 100 ms |
| `F004` | Relés | bit 0 ventoinha baixa, bit 1 ventoinha alta, bit 2 embreagem do A/C, bit 3 bomba de partida a frio |

DID desconhecido responde `7F 22 31`; pedido de tamanho errado, `NO DATA`.

Para ativar o venv: `source .venv/bin/activate` (bash/zsh) ou
`source .venv/bin/activate.fish` (fish). Um comando por linha.

Os arquivos ignorados (`.venv`, caches) continuam na pasta ao trocar de
branch. Para limpar antes de trocar (apaga só arquivos ignorados, nunca código
versionado): `git clean -fdX`.

## Documentação
A referência é o diagrama elétrico da IAW 4CFR do *Diag volume 13 - Flex 1*
(Ciclo Engenharia, págs. 186–197). O material tem direitos autorais e
reprodução proibida, então **não é versionado**: fica só na máquina de
desenvolvimento, em `docs/` (ignorado pelo git). O código traz apenas os dados
transcritos (pinagem, curvas, valores de referência), cada um com a página de
origem.

## Convenções
- **`main`**: somente `docs/`, os arquivos `.md` e a licença. Sem código.
- **`dev`**: somente código. Nasceu vazia (branch órfã) e não carrega docs,
  `.md` nem licença.
- **Features** (`feat/<nome>`): nascem da `dev` e entram na tabela acima.
- **Versões**: cada versão estável ganha a branch `release/X.Y.Z` e a tag
  `vX.Y.Z` no commit `chore(release): X.Y.Z`, com a versão atualizada em
  `src/iaw4cfr/__init__.py`.
- **Commits**: [Conventional Commits](https://www.conventionalcommits.org/pt-br/)
  em inglês, no imperativo (`type(scope): short description`). Tipos: `feat`,
  `fix`, `docs`, `refactor`, `perf`, `test`, `build`, `chore`. Um único autor
  (`augustcaio`), sem trailers `Co-Authored-By`.

## Changelog
Veja [CHANGELOG.md](CHANGELOG.md).

## Licença
MIT. Veja [LICENSE](LICENSE).
