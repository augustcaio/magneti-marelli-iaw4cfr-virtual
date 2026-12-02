# Changelog

Formato baseado em [Keep a Changelog](https://keepachangelog.com/pt-BR/1.1.0/),
versionamento [SemVer](https://semver.org/lang/pt-BR/). Commits seguem
[Conventional Commits](https://www.conventionalcommits.org/pt-br/).

## [Unreleased]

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
