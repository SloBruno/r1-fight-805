"""SIM ONLY launcher for the unmodified real_runner: DDS domain 1 on `lo`, fake MotionSwitcher, isolated fence dir.

Usage: python -m r1fight.sim_runner [real_runner args, e.g. --live --scope full --ipc-managed --command-socket S]
real_runner.py itself is untouched; this wrapper only redirects its transport to the MuJoCo sim (r1fight.sim_dds).
"""
import os
import sys
import types
from pathlib import Path

DOMAIN, IFACE = 1, "lo"
os.environ.setdefault("R1_FIGHT_STATE_DIR", str(Path.home() / ".local/state/r1fight-sim"))
assert "r1fight-sim" in os.environ["R1_FIGHT_STATE_DIR"], "sim runner must not share the real incident fence"


class FakeMotionSwitcherClient:
    """The sim has no firmware controller service: CheckMode reports nothing active; Release is a no-op."""
    def SetTimeout(self, *_): pass
    def Init(self): pass
    def CheckMode(self): return 0, {"name": ""}
    def ReleaseMode(self): return 0, None


def main():
    args = sys.argv[1:]
    if "--interface" in args:
        raise SystemExit("sim_runner fixes the interface to lo; --interface is not accepted")
    sys.argv = [sys.argv[0], "--interface", IFACE] + args
    mod = types.ModuleType("unitree_sdk2py.comm.motion_switcher.motion_switcher_client")
    mod.MotionSwitcherClient = FakeMotionSwitcherClient
    sys.modules[mod.__name__] = mod
    from . import real_runner

    def dds_init(interface):
        assert interface == IFACE
        import unitree_sdk2py.core.channel as channel
        channel.ChannelConfigHasInterface = ('<CycloneDDS><Domain><General><Interfaces><NetworkInterface '
                                             'name="$__IF_NAME__$" priority="default" multicast="default"/>'
                                             '</Interfaces></General></Domain></CycloneDDS>')
        channel.ChannelFactoryInitialize(DOMAIN, IFACE)
        return channel

    real_runner.dds_init = dds_init
    real_runner.main()


if __name__ == "__main__":
    main()
