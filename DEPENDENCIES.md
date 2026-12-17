# Dependências — R1 Fight 805

## Host (máquina que roda o container)

| Item | Versão / nota |
|---|---|
| Ubuntu | 22.04 ou 24.04, x86_64 (o SDK traz `crc_amd64.so` e `crc_aarch64.so`; a imagem foi feita para amd64) |
| Docker | `docker.io` (apt) ou Docker CE; usuário no grupo `docker` |
| Sessão gráfica X11 (ou Xwayland) | a GUI é Tk; `run.sh` usa `DISPLAY`, `/tmp/.X11-unix` e `xhost +SI:localuser:$USER` |
| NIC Ethernet dedicada ao robô | IP fixo `192.168.123.x/24`, sem gateway; robô em `192.168.123.161` |
| Robô R1 | firmware 1.4.2 com secondary development ligado (`rt/lowcmd` aceito) |

Nada de Python/ROS precisa estar instalado no host. Não rode ROS 2 / outro CycloneDDS publicando `rt/lowcmd` ao mesmo tempo.

## Imagem (base `ubuntu:22.04`)

### apt
`python3` (3.10), `python3-venv`, `python3-pip`, `python3-tk`, `tk`, `fonts-dejavu-core`,
`libgl1`, `libglx-mesa0`, `libegl1`, `libglfw3`, `libxrandr2`, `libxinerama1`, `libxcursor1`, `libxi6`, `libx11-6`, `libxext6` (viewer MuJoCo),
`iproute2`, `iputils-ping`, `ca-certificates`.

### Python (venv `/opt/venv`) — diretas (`requirements.txt`)

| Pacote | Versão | Uso |
|---|---|---|
| numpy | 2.2.6 | política, estado |
| onnxruntime | 1.22.1 | inferência `805_fight.onnx` / `clip.onnx` (CPU) |
| PyYAML | 6.0.3 | `pack/config.yaml` |
| cyclonedds | 0.10.2 | DDS (exigido exatamente pelo runner; o wheel já traz a libddsc) |
| mujoco | 3.15.0 | só modo `sim` |

Transitivas fixadas em `requirements.lock` (absl-py, etils, glfw, pyopengl, protobuf, flatbuffers, coloredlogs, sympy, typing-extensions, rich-click…).

### Fonte embarcado

| Componente | Versão | Nota |
|---|---|---|
| unitree_sdk2_python | commit `814556d15970dd2ecf1c9984e845ca02ab07e206` | via `PYTHONPATH`; não instalado por pip porque o wheel omite `utils/lib/crc_*.so`; `opencv-python` do setup.py não é usado |
| r1fight | ver `app/COMMIT` | GUI (`desktop_gui`), executor (`real_runner`), IPC, fence, sim |
| pack 805 | árvore sha256 `19b31aee…8026` (identity.tree_digest) | `checkpoints/805_fight.onnx`, `aux/clip.onnx`, 24 clips CSV |
| modelo R1 MuJoCo | `models/r1/scene.xml` | só simulação |

## Rede / portas

- DDS domínio 0 na NIC do robô (`--interface`), multicast; container com `--net=host`.
- Simulação: DDS domínio 1 em `lo` (isolado do robô).
- IPC GUI↔runner: socket Unix privado em `/data/.local/state/r1-fight-gui/<sessão>/command.sock`.

## Verificado

Em venv limpo Python 3.10 a partir de `requirements.lock` + SDK embarcado + modelos do pacote:
testes `test_desktop_gui`, `test_command_ipc_unittest`, `test_authority_races`, `test_activation_preflight` OK;
dry-run do runner contra o sim MuJoCo OK (50 amostras lowstate, inferência máx. 2 ms, nada publicado).
O build Docker em si precisa ser feito numa máquina com Docker (ver README).
