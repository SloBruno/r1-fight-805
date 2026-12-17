#!/usr/bin/env bash
# OPERATOR ONLY, visible terminal. Opens SSH to the Jetson and starts the runner in its own terminal mode.
# The runner asks for "EU ENTENDO OS RISCOS"; you own r (release+guard), p (policy), q (damp+exit).
# Usage: real/run_real.sh upper   (robot hanging, first test)   |   real/run_real.sh full   (feet on floor, gantry catching)
set -euo pipefail
SCOPE=${1:?scope: upper|full}; HOST=${R1_HOST:-orin-nano}; DEST=${R1_STAGE:-/home/robotikis/r1-fight-staged}
IFACE=${R1_IFACE:-enP8p1s0}; VENV=${R1_VENV:-/home/robotikis/.local/envs/r1-sdk}
case $SCOPE in upper|full) ;; *) echo "scope must be upper|full"; exit 2;; esac
EXTRA=""; [ "${R1_ALLOW_FLOOR:-0}" = 1 ] && EXTRA="--allow-floor"
echo "Robot on gantry? Area clear? Physical E-stop in hand? (see real/REAL_ROBOT_CHECKLIST.md)"; read -r -p "Enter to continue, Ctrl+C to abort: "
exec ssh -t "$HOST" "cd $DEST && $VENV/bin/python -m r1fight.real_runner --live --scope $SCOPE --interface $IFACE $EXTRA"
