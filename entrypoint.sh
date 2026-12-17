#!/usr/bin/env bash
# Container entrypoint. Modes:
#   real [--interface IF] [--scope full|upper] [--allow-floor]   GUI driving the REAL robot (default)
#   sim  [gantry|suspended]                                        GUI + MuJoCo R1 (DDS domain 1 on lo, never the robot)
#   dry  [--interface IF] [--seconds N]                            runner dry run: reads rt/lowstate, publishes nothing
#   shell                                                          bash
set -euo pipefail
export HOME=${HOME:-/data}
[ -w "$HOME" ] || export HOME=/data
mkdir -p /data/logs "$HOME/.local/state"
cd /opt/r1/app
mode=${1:-real}; shift || true
case "$mode" in
  real)  exec python -m r1fight.desktop_gui --real --interface "${R1_IFACE:-enp46s0}" "$@" ;;
  sim)   exec python -m r1fight.desktop_gui --sim "${1:-gantry}" ;;
  dry)   exec python -u -m r1fight.real_runner --interface "${R1_IFACE:-enp46s0}" --scope full "$@" ;;
  shell) exec bash ;;
  *)     exec "$mode" "$@" ;;
esac
