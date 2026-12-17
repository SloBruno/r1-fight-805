#!/usr/bin/env bash
# LOCAL, no robot: compile, pack/code identity, and a dry-run of the exact runner against the MuJoCo sim.
set -euo pipefail
cd "$(dirname "$0")/.."
PY=${R1_SIM_PYTHON:-$HOME/sim/envs/mujoco_g1/bin/python}
CLEAN="env -u PYTHONPATH -u AMENT_PREFIX_PATH -u LD_LIBRARY_PATH -u CYCLONEDDS_URI"
if pgrep -f "r1fight\.(sim_dds|sim_runner)" >/dev/null; then echo "Close the sim GUI/viewer first (same DDS domain and session lock)."; exit 3; fi
echo "== git"; git status --short | grep -v '^?? \(pack\|logs\)' || true; git log --oneline -1
echo "== compile"; $PY -m compileall -q r1fight
echo "== identity"; $CLEAN $PY - <<'P'
from pathlib import Path
from r1fight.identity import tree_digest
r = Path('r1fight')
print('code_sha256', tree_digest(r, python_only=True)); print('pack_sha256', tree_digest(Path('pack')))
P
echo "== dry-run vs sim (publishes nothing)"
$CLEAN $PY -u -m r1fight.sim_dds --mode suspended --no-viewer --seconds 14 >/tmp/r1_preflight_sim.log 2>&1 &
SIM=$!; sleep 5
R1_FIGHT_STATE_DIR=$HOME/.local/state/r1fight-sim $CLEAN $PY -u -m r1fight.sim_runner --seconds 5 | tail -2
wait $SIM || true
echo "OK: local preflight passed"
