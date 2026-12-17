#!/usr/bin/env bash
# Copies code + pack to the Jetson staging dir. NO execution on the robot, no DDS. Run only on purpose.
set -euo pipefail
HOST=${R1_HOST:-orin-nano}; DEST=${R1_STAGE:-/home/robotikis/r1-fight-staged}
cd "$(dirname "$0")/.."
bash real/preflight_local.sh
echo "Will copy r1fight/ pack/ to $HOST:$DEST (sim_* files excluded). Ctrl+C to abort."; sleep 5
ssh "$HOST" "mkdir -p $DEST"
rsync -a --delete --exclude '__pycache__' --exclude 'sim_*.py' --exclude 'desktop_*.py' r1fight "$HOST:$DEST/"
rsync -a --delete pack "$HOST:$DEST/"
ssh "$HOST" "cd $DEST && sha256sum pack/config.yaml pack/checkpoints/*.onnx && ls"
echo "Staged. Next: operator runs real/run_real.sh in a visible terminal."
