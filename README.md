# R1 Fight 805 — Docker

Pacote da UI de controle da luta (janela Tk "R1 PRO / FIGHT 805") + executor `real_runner` + pack da política,
para rodar em outro Ubuntu sem instalar nada além do Docker. Inclui também o modo simulação MuJoCo.

Origem: `~/r1-fight-gui` commit em `app/COMMIT`. SDK: `unitree_sdk2_python` @ `814556d`.

## 0. Preparar o robô: painel jailbreak da Legion (habilitar `rt/lowcmd`)

O R1 AIR/PRO vem com *secondary development* travado: sem isso o robô ignora o `rt/lowcmd` e a luta não funciona.
O robô precisa já estar com o jailbreak (root via UniShell) e com o **Unitree Firmware Tools** da Legion instalado
([legion1581/unitree_firmware_tools](https://github.com/legion1581/unitree_firmware_tools/tree/v2),
guia: [wiki.robolegion.com/en/r1/sdk-unlock](https://wiki.robolegion.com/en/r1/sdk-unlock)).

A cada vez que for usar (depois de ligar o robô):

1. Com o cabo ligado (PC em `192.168.123.100/24`), abra no navegador o painel do robô: **http://192.168.123.161:8080**
2. Entre com a senha **`robolegion`** (senha padrão do painel; pode ser trocada em *Settings*).
3. Abra a página **Secondary Development** e clique no ícone de **recarregar** (refresh). Isso amostra os checks ao vivo
   e habilita o `rt/lowcmd`. Confira que *Secondary development* está **on** e `rt/lowcmd on the wire` não aparece como *encrypted*.
4. Só então rode `./run.sh dry` (deve mostrar `lowstate_samples` ≥ 50 e `preflight_problems: []`) e depois a GUI.

Se o painel não abrir: `ping 192.168.123.161`; confira que o firmware tools está rodando no robô
(`/unitree/dev/unitree_firmware_tools/start.sh`).

## 1. Gerar a imagem (máquina com o código)

```bash
cd r1-fight-docker
./build.sh            # docker build + docker save -> r1-fight-805-image.tar.gz (+ .sha256)
```

## 2. Levar para o outro Ubuntu

Copie `r1-fight-805-image.tar.gz` e `run.sh` (só isso). No destino:

```bash
sudo apt install -y docker.io && sudo usermod -aG docker $USER   # relogar depois
docker load -i r1-fight-805-image.tar.gz
```

## 3. Rede do robô

Cabo Ethernet do PC ao R1, IP fixo na mesma sub-rede do robô (robô `192.168.123.161`), sem gateway:

```bash
nmcli con add type ethernet ifname <nic> con-name r1 ipv4.method manual ipv4.addresses 192.168.123.100/24 ipv4.never-default yes
ping 192.168.123.161
```

O robô precisa estar com secondary development / `rt/lowcmd` liberado (firmware tools da Legion).

## 4. Rodar

```bash
R1_IFACE=<nic> ./run.sh dry --seconds 6   # só lê rt/lowstate; confirma comunicação, não publica nada
R1_IFACE=<nic> ./run.sh                   # GUI no ROBÔ REAL (scope full)
./run.sh real --scope upper               # só braços/cintura, pernas presas
./run.sh real --allow-floor               # libera deitar/levantar (z c u)
./run.sh sim gantry                        # GUI + MuJoCo, nunca toca o robô (DDS domínio 1 em lo)
./run.sh shell
```

Na GUI: **1** Abrir executor (digitar `EU ENTENDO OS RISCOS`) → **2** Liberação + guarda → **3** Iniciar política →
golpes pelos botões/teclas, andar com setas (`,` `.` = lados, espaço = parar). **Q** amortece e sai.
Andar no máximo do pack: frente 1,0 m/s, trás 0,8, lados 1,0, giro 1,5 rad/s.

Logs e estado (lock de sessão, marcador de incidente) ficam em `~/r1-fight-data` no host (`R1_DATA` muda).

## Segurança

- Robô suspenso, E-stop físico na mão. `Q` não é E-stop.
- Bloqueios do runner continuam: chamada SDK já reservada pode executar após STOP; escrita DDS não é cancelável; não há confirmação física de amortecimento.
- Perda do cabo de rede = lowstate velho > 50 ms → o runner amortece (kp=0); o robô cai se não estiver suspenso.
- Após sair, o controlador do firmware NÃO volta sozinho: use o controle remoto ou reinicie o robô.
- O marcador de incidente de sessões anteriores é limpo automaticamente ao abrir em modo real (decisão do operador).

## Arquivos

| Arquivo | Função |
|---|---|
| `Dockerfile` | Ubuntu 22.04 + Python 3.10 venv + Tk + libs GL |
| `requirements.txt` / `requirements.lock` | dependências diretas / todas fixadas |
| `entrypoint.sh` | modos `real`, `sim`, `dry`, `shell` |
| `run.sh` | `docker run` com `--net=host`, X11, uid do usuário, volume de dados |
| `build.sh` | build + export `.tar.gz` |
| `app/` | `r1fight/` (código), `pack/` (política ONNX + clips), `real/`, `tests/` |
| `vendor/unitree_sdk2_python` | SDK Unitree (usado do fonte: o wheel não traz `crc_*.so`) |
| `models/r1` | modelo MuJoCo do R1 (só simulação) |

Ver `FUNCIONAMENTO.md` (arquitetura, fases, comandos) e `DEPENDENCIES.md` (versões).
