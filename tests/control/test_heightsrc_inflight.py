"""heightsrc in flight: only LOITER/GUIDED, lidar must be OK.  python3 tests/control/test_heightsrc_inflight.py"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from src.logic.master.cmd_nodes.mavlink_cmd import MAVLinkCLI  # noqa: E402


class VS:
    HEIGHT_SOURCE_NAMES = {1: "LIDAR", 2: "BARO"}

    def __init__(self, armed, mode):
        self.armed, self.mode, self.src = armed, mode, 2

    def is_armed(self):
        return self.armed

    def get_packet(self, name):
        return {"custom_mode": self.mode} if name == "HEARTBEAT" else None

    def get_height_source_set(self):
        return self.src

    def set_height_source_set(self, s):
        self.src = s


class AH:
    def __init__(self, ok):
        self.ok = ok

    def lidar_ok(self):
        return self.ok


class Mgr:
    def __init__(self, vs, lidar=True):
        self.state, self.auto_height, self.sent = vs, AH(lidar), []

    def is_healthy(self):
        return True

    def set_ekf_source_set(self, s):
        self.sent.append(s)
        return True


def cli(mgr):
    c = MAVLinkCLI.__new__(MAVLinkCLI)
    c.manager, c.log = mgr, lambda *a, **k: None
    c._event_seq = lambda: 0
    c._wait_ack = lambda *a, **k: 0
    return c


def test_inflight_guided_lidar_ok():
    m = Mgr(VS(True, 4))
    assert cli(m).cmd_heightsrc(["lidar"]) == "HEIGHTSRC_LIDAR" and m.sent == [1]


def test_inflight_althold_refused():
    m = Mgr(VS(True, 2))
    assert cli(m).cmd_heightsrc(["lidar"]) == "HEIGHTSRC_REFUSED_MODE" and not m.sent


def test_inflight_bad_lidar_refused():
    m = Mgr(VS(True, 5), lidar=False)
    assert cli(m).cmd_heightsrc(["lidar"]) == "HEIGHTSRC_REFUSED_LIDAR" and not m.sent


def test_inflight_back_to_baro_ok():
    m = Mgr(VS(True, 5), lidar=False)
    assert cli(m).cmd_heightsrc(["baro"]) == "HEIGHTSRC_BARO" and m.sent == [2]


if __name__ == "__main__":
    for n, f in list(globals().items()):
        if n.startswith("test_"):
            f()
            print("ok", n)
