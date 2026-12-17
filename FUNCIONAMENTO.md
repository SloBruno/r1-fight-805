# Funcionamento — R1 Fight 805

## Visão geral

```
 ┌───────────── container (ou host) ─────────────┐
 │                                               │
 │  desktop_gui (Tk)  ──IPC socket Unix──►  real_runner ──DDS rt/lowcmd 500 Hz──►  R1
 │   botões / teclas      (status, prepare,      ▲  MimicCore (ONNX)          ◄──rt/lowstate──
 │                         start, action,        │  policy 50 Hz
 │                         walk, exit)           │  supervisor + watchdogs
 └───────────────────────────────────────────────┘
```

- **`r1fight/desktop_gui.py`** — a janela. Não fala DDS: só manda comandos de estado verificado pelo socket IPC
  privado (`0700`, checa uid/pid do processo par) e mostra fase, recibos e o log do executor.
- **`r1fight/real_runner.py`** — o executor. Lê `rt/lowstate`, roda a política, escreve `rt/lowcmd` (24 juntas) com CRC.
  É o único publisher. Com `--ipc-managed` recebe o ciclo de vida pela GUI em vez do teclado.
- **`r1fight/mimic_core.py`** — política FSM 805 (MimicPunch): rede "twist" para guarda/andar + 21 golpes
  (clips VQ) na mesma rede; `clip.onnx` gera os latentes dos golpes.
- **`r1fight/command_ipc.py`** — protocolo IPC (JSON por linha, TTL 0,2 s, IDs únicos, sem repetição).
- **`r1fight/session_fence.py`** — lock de sessão (um executor por vez) e marcador de incidente.
- **`pack/`** — `config.yaml` (ganhos, limites, twist), `checkpoints/805_fight.onnx`, `aux/clip.onnx`, clips CSV.

## Pré-requisito no robô

`rt/lowcmd` só é aceito com *secondary development* ligado pelo painel jailbreak da Legion
(http://192.168.123.161:8080, senha `robolegion`, página **Secondary Development** → **recarregar**). Ver README, passo 0.

## Ciclo de vida (fases do executor)

| Passo na GUI | Fase | O que acontece |
|---|---|---|
| 1 · Abrir executor | `idle` | sobe o `real_runner --live --ipc-managed`; preflight: ≥50 amostras de lowstate, estado finito |
| 2 · Liberação + guarda | `seed → ramp → hold` | libera o serviço de movimento do firmware (MotionSwitcher, ex. `ai`), cria o publisher, inicia o writer 500 Hz, rampa de 3 s da pose medida até a guarda |
| 3 · Iniciar política | `policy` | a rede passa a gerar os alvos a 50 Hz |
| golpes / andar | `policy` | golpe = combo do controle injetado na política; andar = comando twist enquanto a tecla/botão está segurado (solta → para em 0,6 s) |
| Q · Amortecer + sair | `damp` | kp=0 em todas as juntas, 2 s publicando amortecimento, sai |

Qualquer fase → `damp` se: lowstate com mais de 50 ms, estado/alvo não finito, erro da política.
Inclinação > 60° só gera aviso.

## Andar

Comandos (m/s, m/s, rad/s) = máximos do pack:

| Tecla / botão | vx | vy | yaw |
|---|---|---|---|
| ↑ | 1,0 | 0 | 0 |
| ↓ | −0,8 | 0 | 0 |
| ← / → | 0 | 0 | ±1,5 |
| `,` / `.` | 0 | ±1,0 | 0 |
| espaço | parar | | |

O `MimicCore` filtra (passa-baixa 0,5 Hz), aplica zona morta (0,2 / 0,4 / 0,6) e soma offset +0,05 em vx.
Por isso comandos pequenos (ex.: −0,25 para trás) não andam.

## Golpes (teclas)

`1` soco reto · `2`/`3` gancho esq./dir. · `4` gancho baixo · `5` combo de socos · `6` combo de ataque ·
`7` chute frontal · `8`/`9` chute lateral esq./dir. · `0` joelhada · `t` meia-volta · `j`/`l`/`k` esquivas ·
`x` bloqueio · `b` postura de boxe · `y`/`g` provocações · `s` parar golpe ·
`z`/`c` deitar de frente/costas, `u` levantar (só com `--allow-floor`).

## GUI — detalhes que importam

- Durante o passo 2 o executor fica ocupado e responde `expired`/`busy` ao status; a GUI tolera isso por até 45 s.
- A confirmação Sim/Não congela a tela; o comando confirmado não é descartado pelo detector de "UI travada".
- Segurar seta: o X11 repete soltar/apertar; a GUI só considera solto após 120 ms sem nova tecla.
- Perder o foco da janela, minimizar ou travar a UI > 0,3 s → zera o andar.
- Se a GUI perder o status ou a sessão mudar → "INCERTO / BLOQUEADO" (só Q fica liberado).

## Simulação

`./run.sh sim gantry` — `sim_dds.py` simula o R1 no MuJoCo e publica lowstate no DDS **domínio 1 em `lo`**;
`sim_runner.py` roda o mesmo `real_runner` sem alterar, trocando só o MotionSwitcher por um falso.
"Soltar gantry" (ou Enter no viewer) solta o robô. Nunca alcança o robô real.

## Limitações conhecidas

- Chamada SDK já reservada pode executar após STOP; escrita DDS não é cancelável; não há confirmação física de amortecimento.
- Após sair, o controlador do firmware não é restaurado (controle remoto ou reboot).
- Cabo de rede solto → lowstate velho → amortece → o robô cai se não estiver suspenso.
