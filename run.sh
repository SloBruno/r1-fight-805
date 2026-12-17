#!/usr/bin/env bash
# Host launcher. Usage:
#   ./run.sh                       real robot GUI on enp46s0 (R1_IFACE=... to change)
#   ./run.sh real --scope upper    extra args go to the GUI
#   ./run.sh sim [gantry|suspended]
#   ./run.sh dry --seconds 6       read-only check of rt/lowstate
#   ./run.sh shell
set -euo pipefail
IMAGE=${R1_IMAGE:-r1-fight-805:latest}
DATA=${R1_DATA:-$HOME/r1-fight-data}          # logs + session lock/incident marker persist here
mkdir -p "$DATA"
IFACE=${R1_IFACE:-enp46s0}

if [ "${1:-real}" != "sim" ] && [ "${1:-real}" != "shell" ] && ! ip link show "$IFACE" >/dev/null 2>&1; then
  echo "Interface $IFACE não existe. Use R1_IFACE=<nic ligada ao robô> ./run.sh (ip -br a)"; exit 2
fi

# Let the container (running as your uid) open windows on your X display
command -v xhost >/dev/null && xhost +SI:localuser:"$(id -un)" >/dev/null 2>&1 || true
XAUTH=${XAUTHORITY:-$HOME/.Xauthority}
XARGS=(-e DISPLAY="${DISPLAY:-:0}" -v /tmp/.X11-unix:/tmp/.X11-unix:ro)
[ -f "$XAUTH" ] && XARGS+=(-e XAUTHORITY=/tmp/.Xauthority -v "$XAUTH":/tmp/.Xauthority:ro)
GPU=(); [ -e /dev/dri ] && GPU=(--device /dev/dri)

# --net=host: DDS multicast to the robot on the real NIC. --ipc=host: CycloneDDS shared memory.
exec docker run --rm -it --name r1-fight \
  --net=host --ipc=host \
  --user "$(id -u):$(id -g)" -e HOME=/data -e R1_IFACE="$IFACE" \
  -v "$DATA":/data \
  "${XARGS[@]}" "${GPU[@]}" \
  "$IMAGE" "$@"
