# Changelog

Formato baseado em [Keep a Changelog](https://keepachangelog.com/pt-BR/1.1.0/),
versionamento [SemVer](https://semver.org/lang/pt-BR/). Commits seguem
[Conventional Commits](https://www.conventionalcommits.org/pt-br/).

## [Unreleased]

## [0.3.0] - 2026-12-02

Completa os dados OBD-II para o projeto de dashboard. Branch `release/0.3.0`,
tag `v0.3.0`.

### Added
- Sonda 2 pós-catalisador (suposição: o diagrama mostra só uma sonda): PIDs 13
  e 15 (#15).
- Correção de combustível de longo prazo (PID 07): o etanol aprende por 180 s
  depois de ligar ou abastecer, e a correção de longo prazo aprende fora dessa
  janela (#15).
- Modo 22 com DIDs próprios do simulador (não Ford) 0x2001–0x2007: etanol,
  injeção, corretor de marcha lenta, atuadores, imobilizador (só estado),
  lambda desejado e estado do motor; revisado pela segurança (#15).

### Changed
- P0171/P0172 consideram a correção total (curto × longo prazo) (#15).

## [0.2.0] - 2026-12-02

Aplica o guia de um especialista externo e adiciona a ponte OBD-II.
Branch `release/0.2.0`, tag `v0.2.0`.

### Added
- Ponte ELM327 v1.5 virtual por TCP (`iaw4cfr obd`), com modos 01/03/04 e
  comandos AT de configuração, para RealDash e apps OBD-II; revisada pela
  segurança (#14).
- Tensão da bateria e do alternador, lida pela ECU, com os DTCs P0562/P0563 (#12).
- Controle de marcha lenta pelo corretor: alvo 850 rpm, ou 940 rpm com A/C (#13).

### Changed
- Calibração de referência do Rocam 1.0 Flex (guia externo, não verificado no
  carro): corte de giro 6400 rpm, VSS 4050 pulsos/km, termostática 95 °C,
  ventoinhas 100/95 e 105/101 °C, A/C 85 % e 108 °C, partida a frio 18 °C (#11).
- A água passa do ponto da termostática e a ventoinha atua; o cenário
  `aquecimento` mostra o ciclo térmico (#11).

### Fixed
- A falha simulada vale só na fase em que foi injetada (#10).

## [0.1.0] - 2026-12-02

Primeira versão: ECU virtual em simulação pura, sem validação em hardware.
Branch `release/0.1.0`, tag `v0.1.0`.

### Added
- Pinagem das 51 vias usadas do conector de 80 vias, com função, cor do fio,
  direção, tipo e página de origem (#1).
- Modelos elétricos dos sensores de temperatura do ar e da água (NTC) e de
  pressão absoluta, além da conversão AD de 10 bits (#2).
- Motor Rocam 1.0 simplificado e determinístico, com sinais de roda fônica
  36-1, sonda lambda, detonação e velocidade (#3).
- Núcleo da ECU: condicionamento das entradas, valores de emergência e
  estados do motor com histerese (#4).
- Injeção speed-density, avanço de ignição, enriquecimentos de partida e
  aquecimento, malha fechada lambda e aprendizado do teor de etanol (#5).
- Comandos de todas as saídas (injetores, bobina de centelha perdida, corretor
  de marcha lenta, relés, cânister e aquecimento da sonda), mapeados nas vias (#6).
- Imobilizador emulado (HMAC-SHA256 genérico) com bloqueio por tentativas e
  falha segura, revisado pela segurança (#7).
- Diagnóstico com códigos OBD-II genéricos, confirmação por tempo, memória,
  quadro congelado e luz de injeção; detecta circuito aberto no sensor de
  pressão (#8).
- Linha de comando `iaw4cfr` com seis cenários, leituras ao vivo em tabela ou
  CSV e tabela de vias (#9).

### Known issues
- Constantes fora do diagrama são suposições (`shortcut:` no código).
- Vias 70, 54, 60/68, A/C e 42, polaridade do relé R06 e caminho da luz de
  injeção (via 8 ou CAN) a confirmar.
- O motor simulado segura a água em 90 °C e não tem atraso de escapamento.
