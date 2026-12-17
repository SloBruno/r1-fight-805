# Fight session fence and recovery

All participating Fight runners and recovery commands on the Jetson must use the same local `R1_FIGHT_STATE_DIR` (default `~/.local/state/r1fight`). Do not delete or replace `session.lock`: flock is advisory, local to that inode, and does not exclude other DDS clients, older runners, or the physical remote. Different users or overridden state directories do not share the fence. The lock remains held until runner process exit, including if cleanup returns with a blocked daemon writer.

A release/output incident is atomically published in `release-uncertain` with an incident token. The runner prints the token; it can also be inspected in the marker. The marker persists after exit and is not proof of robot state. After independent operator inspection, and only when no participating runner is active, clear precisely that incident with:

```
python -m r1fight.session_fence --operator-ack --incident-token TOKEN
```

The recovery command takes the same nonblocking lock and uses no DDS. A legacy marker with the exact old text requires `--operator-ack --legacy-ack` instead, without a token. Unknown or malformed markers are refused. Do not manually remove markers or lock files as a substitute for investigating an incident. Clearing this Jetson marker does not clear any separate UI-host interlock or prove damping, controller restoration, or physical safety.
