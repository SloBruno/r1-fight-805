# R1 real robot: prepared, NOT released

Nothing here has been run against hardware. `real_runner.py` is unchanged and still carries the README's open blockers
(an SDK call already reserved can run after STOP; an in-flight DDS Write cannot be cancelled; no physical damping receipt).
The GUI has no path to the robot; the real run is the runner's own visible terminal (`r` release+guard, `p` policy, `q` damp+exit).

## Order
1. Close the sim, then `bash real/preflight_local.sh` (compile, code/pack sha256, dry-run vs sim).
2. `bash real/stage_to_robot.sh` copies `r1fight/` + `pack/` to `orin-nano:/home/robotikis/r1-fight-staged` (no execution). Compare the printed sha256 with step 1.
3. On the Jetson confirm: robot-bus NIC has carrier + IPv4 (was NO-CARRIER on enP8p1s0 earlier), `r1-sdk` venv has cyclonedds 0.10.2, `rt/lowstate` arrives (run the runner WITHOUT --live first: dry run publishes nothing).
4. First live test: robot on gantry, `real/run_real.sh upper` (legs locked, arms/waist only). One action, then `q`.
5. Only then `real/run_real.sh full` with feet on floor and gantry catching. Floor keys (z c u) need `R1_ALLOW_FLOOR=1`; leave off until upper/full pass.

## Differences sim vs robot to watch
- Runner kills torque if lowstate is older than 50 ms: check Wi-Fi/NIC jitter; the sim itself hit this under CPU load.
- Real firmware controller must be released by `r` (MotionSwitcher); the sim fakes it. Release can make the robot fall: gantry required.
- Sim torso leans ~6 deg while standing and falls about 2 s after a walk stop: unexplained, not seen on hardware.
- Keep the physical E-stop independent; `q` is not an E-stop.
