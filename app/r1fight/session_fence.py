"""Host-local cooperative Fight session fence and explicit incident recovery.

All cooperating runners and recovery commands must share R1_FIGHT_STATE_DIR.
This does not fence independent DDS writers or prove physical robot state.
"""
import argparse
import fcntl
import json
import os
from pathlib import Path
import secrets
import tempfile


class SessionFence:
    def __init__(self, state_dir=None):
        self.state_dir = Path(state_dir or os.environ.get(
            "R1_FIGHT_STATE_DIR", str(Path.home() / ".local/state/r1fight")))
        self.marker = self.state_dir / "release-uncertain"
        self.fd = None

    def __enter__(self):
        self.state_dir.mkdir(parents=True, exist_ok=True)
        self.fd = os.open(self.state_dir / "session.lock", os.O_CREAT | os.O_RDWR | os.O_CLOEXEC, 0o600)
        try:
            fcntl.flock(self.fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BaseException:
            os.close(self.fd)
            self.fd = None
            raise
        return self

    def __exit__(self, *args):
        os.close(self.fd)
        self.fd = None

    def _sync_dir(self):
        fd = os.open(self.state_dir, os.O_RDONLY | os.O_DIRECTORY)
        try:
            os.fsync(fd)
        finally:
            os.close(fd)

    def begin_incident(self):
        if self.fd is None:
            raise RuntimeError("session lock required")
        token = secrets.token_hex(32)
        fd, temp = tempfile.mkstemp(prefix=".incident-", dir=self.state_dir)
        try:
            with os.fdopen(fd, "w") as f:
                json.dump({"version": 1, "incident_token": token}, f)
                f.write("\n")
                f.flush()
                os.fsync(f.fileno())
            # Atomic publication without replacing an existing incident.
            os.link(temp, self.marker)
            self._sync_dir()
        finally:
            os.unlink(temp)
        return token

    def inspect(self):
        if self.fd is None:
            raise RuntimeError("session lock required")
        try:
            raw = self.marker.read_bytes()
        except FileNotFoundError:
            return {"status": "clear"}
        try:
            data = json.loads(raw)
        except (ValueError, UnicodeError):
            data = None
        if isinstance(data, dict) and data.get("version") == 1 and isinstance(data.get("incident_token"), str) and data["incident_token"]:
            return {"status": "incident", "incident_token": data["incident_token"]}
        if raw == b"Release/output attempted; operator recovery required.\n":
            return {"status": "legacy"}
        return {"status": "malformed"}

    def recover(self, token, operator_ack=False, legacy_ack=False):
        if self.fd is None:
            raise RuntimeError("session lock required")
        if not operator_ack:
            raise ValueError("explicit --operator-ack required")
        raw = self.marker.read_bytes()
        try:
            data = json.loads(raw)
        except (ValueError, UnicodeError):
            data = None
        if isinstance(data, dict) and data.get("version") == 1 and isinstance(data.get("incident_token"), str) and data["incident_token"]:
            if not token or not secrets.compare_digest(data["incident_token"], token):
                raise ValueError("incident token mismatch")
        else:
            if raw != b"Release/output attempted; operator recovery required.\n":
                raise ValueError("unrecognized or malformed marker; refusing recovery")
            if not legacy_ack:
                raise ValueError("legacy or invalid marker requires --legacy-ack")
            if token:
                raise ValueError("legacy recovery must not supply an incident token")
        self.marker.unlink()
        self._sync_dir()


def inspect_state(state_dir=None):
    try:
        with SessionFence(state_dir) as fence:
            return fence.inspect()
    except BlockingIOError:
        return {"status": "busy"}


def main():
    parser = argparse.ArgumentParser(description="Inspect or clear a Fight interlock only after operator inspection; no DDS is used.")
    parser.add_argument("--inspect", action="store_true")
    parser.add_argument("--operator-ack", action="store_true")
    parser.add_argument("--incident-token")
    parser.add_argument("--legacy-ack", action="store_true")
    args = parser.parse_args()
    if args.inspect:
        if args.operator_ack or args.incident_token or args.legacy_ack:
            parser.error("--inspect cannot be combined with recovery flags")
        print(json.dumps(inspect_state()))
        return
    with SessionFence() as fence:
        fence.recover(args.incident_token, args.operator_ack, args.legacy_ack)
    print("Interlock cleared; this does not verify robot state or exclude other DDS writers.")


if __name__ == "__main__":
    main()
