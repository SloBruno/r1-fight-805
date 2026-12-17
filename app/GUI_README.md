# Standalone R1 Fight GUI — local adapter candidate

## Availability / launch

GUI is implemented and available now; **physical execution is NOT approved or enabled**.
No terminal operator UX; the application opens stopped and does not automatically start even the fake executor.

```
cd /home/bruno/r1-fight-gui
/usr/bin/python3 -m r1fight.desktop_gui
```

Installed desktop entries:
- `/home/bruno/Desktop/R1 Fight 805 - Teste local.desktop`
- `/home/bruno/.local/share/applications/r1-fight-gui-local-test.desktop`

Portable source entry: `desktop/r1-fight-gui.desktop` (host-specific Path is explicit).
All entries set `Terminal=false`. `/usr/bin/python3` has Tk 8.6 and runs without extra framework dependencies.

## Implemented controls

- Explicit local executor start; prepare/release confirmation; separately confirmed policy start after `hold`.
- Phase/readiness versus command acceptance are displayed separately. A reply is NOT DDS delivery or physical motion.
- All 22 exact `KEYMAP` actions sourced from `command_ipc.ACTIONS`, not duplicated policy mappings; disabled floor actions remain visible.
- Hold arrows and comma/period or mouse controls. Release, leaving a mouse control, focus loss, minimize and Space request walking zero. Space is NOT an emergency stop and does not stop the current strike; `s` remains the original stop-current-move action.
- Mouse/keyboard holds are renewed every worker cycle; stale GUI heartbeat (>0.3 s) drops queued motion and requests zero. Runner walking lease remains unchanged (0.6 s).
- Q / exit requests the existing authenticated `exit` operation, retaining runner kp=0 damping semantics. It never selects/restores a firmware mode.
- Error display and logs stay open after errors or executor exit. Uncertain outcomes latch a local inhibit. No retry/reconnect/rearm. Exit is still attempted once if the session is known.
- Window closure while child runs requests exit and leaves the window open. An exited child is not evidence of physical stop.
- Private per-session socket, owner/mode checks, SO_PEERCRED child PID/UID verification, runner session token, unique request IDs, bounded IO, no ambiguous-command retries.
- Only `desktop_fake_runner` can be spawned in this candidate. It uses the actual CommandIPC server but no SDK, DDS, mode RPC, physical policy or actuator objects. There is no arbitrary-socket attachment option or physical bypass flag.

## Binding physical blockers (pre-existing runner e392a7e)

Runner `begin_operation()` reserves release/publisher/write under lock, then calls SDK outside it. An already reserved call can execute AFTER STOP. Existing fake-SDK regression `test_q_after_reservation_can_precede_actual_sdk_call` deliberately demonstrates that behavior; its passing is NOT a release gate.
An in-flight DDS Write cannot be cancelled/bounded by the GUI; a late write may complete after exit. `test_hung_write_exits_uncertain_without_second_writer` checks uncertainty, not physical stopping. IPC exit bypasses the runner loop, but shares supervisor locking and the server's single-client request handling. IO deadlines and a priority GUI queue do not cancel admitted SDK work. There is no final physical rest/damping receipt, no automatic restoration, and status omits the supervisor reason / full watchdog telemetry. New physical-run wiring and operator validation are still required after those gates are resolved. No physical runner command is provided here to bypass them.

Runner, watchdogs, walking magnitudes, tilt warning-only logic, and q semantics were not edited. Real incident marker `/home/bruno/.local/state/r1fight/release-uncertain` was not cleared or modified; before/after SHA256 was `56ac6442a684d45efa20dcaf3de170fff212d2f381a891cf6cb3001dfa85bc19`. Fake state/logs are isolated under `~/.local/state/r1-fight-gui/<uuid>/`.

## Last-error inspection

The candidate *does* now have `logs/live-20261209T214740.jsonl`; an observed read contained 22,484 policy records with monotonics 646.271114719 through 1110.289620128, last `idle (guard)`, age 10.586193 ms. The file had grown between initial inventory and parsing. This is historical policy telemetry, not evidence of current readiness and not an exception log. No captured terminal stderr/traceback explaining the previously reported unknown error was found in that candidate. Do not infer a cause from this log or launch a runner to reproduce it during GUI development.

## Validation

- Initial adapter tests failed before implementation (`ModuleNotFoundError`), then passed.
- 13 focused adapter + real Tk event-loop tests pass on the actual desktop interpreter `/usr/bin/python3`: inventory; all action routing; hold/release/Space/focus; confirmation cancel; phase vs accepted; child/socket lifecycle; uncertain failures; session changes; GUI-stall zero; errors keep app open; physical launch is unconditionally blocked.
- All 10 repository test files executed in isolated fresh interpreters: **63 passed, 1 failed**. Raw logs: `/home/bruno/.hermes/cache/scratch/r1-gui-isolated-tests/`.
- The one failure is existing `test_ui_socket_contract.py::ContractTest::test_real_node_client_with_actual_runner`: its external shared-UI `snapshot.CODE` is pinned to a different approved code-tree hash; adding GUI modules changes the full code-tree digest. Shared UI and approved hashes were deliberately NOT edited to force a pass.
- Single-process full collection first failed because existing tests leave a fake `onnxruntime` in `sys.modules`. Isolated file execution avoided that existing cross-test contamination. No full-suite pass is claimed.
- `desktop-file-validate` and `git diff --check` pass.
- Screenshots: `evidence/before-stopped.png`, `evidence/after-policy-fake.png`, `evidence/desktop-launch-stopped.png`. The policy screenshot is explicitly fake, not hardware evidence.

No live runner, physical SDK client, mode RPC, actuator publisher or robot motion was started by this development task. Existing fake-SDK tests exercise their own transport doubles only.

## Cartwheel

Not mapped into Fight 805. Separate evidence is `/home/bruno/r1-cartwheel-audit/GUI_CATALOG_HANDOFF.json`; parent reports `physical_enabled=false`, Actor 804 / Take111 simulation only. No enabled cartwheel button or substitute backflip is present.
