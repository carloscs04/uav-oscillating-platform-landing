"""
test_pos_hold.py - POSITION HOLD stage (Pi position targets) and PadLocator, no hardware.

    python3 tests/control/test_pos_hold.py
    python3 -m pytest tests/control/test_pos_hold.py
"""

import math
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from src.logic.control.guided_sender import GUIDED, GuidedSender  # noqa: E402
from src.logic.control.pad_locator import PadLocator, body_to_ne  # noqa: E402


class FakeVehicle:
    def __init__(self):
        self.pk = {}

    def put(self, name, data, age=0.0):
        self.pk[name] = (data, time.time() - age)

    def get_packet_with_time(self, name):
        return self.pk.get(name, (None, None))


class FakeMav:
    def __init__(self):
        self.state = FakeVehicle()
        self.pos, self.vel = [], []

    def send_position_local(self, n, e, d, yaw):
        self.pos.append((n, e, d, yaw))

    def send_velocity_body(self, f, r, d):
        self.vel.append((f, r, d))

    def disarm(self):
        pass


class FakeVision:
    def __init__(self):
        self.ls, self.pt = {}, {}

    def get_landing_shadow(self):
        return dict(self.ls)

    def get_pixel_target(self):
        return dict(self.pt)


def setup(n=0.0, e=0.0, d=-1.0, yaw=0.0, h=1.0, pad=True):
    mav, vis = FakeMav(), FakeVision()
    mav.state.put("HEARTBEAT", {"custom_mode": GUIDED, "base_mode": 128})
    mav.state.put("LOCAL_POSITION_NED", {"x": n, "y": e, "z": d, "vx": 0.0, "vy": 0.0, "vz": 0.0})
    mav.state.put("ATTITUDE", {"yaw": yaw})
    vis.ls = {"h_m": h, "t": time.monotonic(), "v_fwd": 0, "v_right": 0, "v_down": 0}
    if pad:                                       # marker in view right under the drone
        see_pad(vis, 0.0, 0.0, stamp=0.5)
    s = GuidedSender(mav, vis, log=lambda *a, **k: None, start_thread=False)
    return mav, vis, s


def see_pad(vis, fwd, right, stamp):
    vis.pt = {"detected": True, "follow": True, "pad_fwd_m": fwd, "pad_right_m": right,
              "stamp": stamp, "age_s": 0.0, "frame_age_s": 0.0}


def test_body_to_ne():
    n, e = body_to_ne(1.0, 0.0, math.pi / 2)        # facing east: forward = east
    assert abs(n) < 1e-9 and abs(e - 1.0) < 1e-9
    n, e = body_to_ne(0.0, 1.0, 0.0)                # facing north: right = east
    assert abs(n) < 1e-9 and abs(e - 1.0) < 1e-9


def test_locator_still_pad_is_still():
    loc = PadLocator(tau_s=0.0)
    # drone at (0,0) sees the pad 0.1 m ahead; then at (0.1,0) it sees it 0 m ahead: same point
    a = loc.update(0.1, 0.0, 0.0, (0.0, 0.0), (0.0, 0.0), 0.0, 0.0)
    b = loc.update(0.0, 0.0, 0.0, (0.1, 0.0), (0.0, 0.0), 0.0, 0.1)
    assert abs(a[0] - 0.1) < 1e-9 and abs(b[0] - 0.1) < 1e-9


def test_locator_uses_position_at_frame_time():
    loc = PadLocator(tau_s=0.0)
    # packet says drone at n=0.10 moving 0.5 m/s north, frame was 0.1 s older -> drone was at 0.05
    p = loc.update(0.05, 0.0, 0.0, (0.10, 0.0), (0.5, 0.0), 0.1, 0.0)
    assert abs(p[0] - 0.10) < 1e-9


def test_locator_ignores_single_jump():
    loc = PadLocator(tau_s=0.0, jump_m=0.25, jump_n=3)
    loc.update(0.0, 0.0, 0.0, (0.0, 0.0), (0.0, 0.0), 0.0, 0.0)
    p = loc.update(1.0, 0.0, 0.0, (0.0, 0.0), (0.0, 0.0), 0.0, 0.1)
    assert p == (0.0, 0.0)
    loc.update(1.0, 0.0, 0.0, (0.0, 0.0), (0.0, 0.0), 0.0, 0.2)
    p = loc.update(1.0, 0.0, 0.0, (0.0, 0.0), (0.0, 0.0), 0.0, 0.3)
    assert p == (1.0, 0.0)


def test_pos_holds_here_without_pad_and_keeps_heading():
    mav, vis, s = setup(n=1.0, e=2.0, d=-1.0, yaw=0.7, h=0.6)
    ok, _ = s.select("pos", 0.6)
    assert ok and s.stage == "pos"
    s.tick()
    n, e, d, yaw = mav.pos[-1]
    assert (round(n, 6), round(e, 6), round(d, 6)) == (1.0, 2.0, -1.0) and yaw == 0.7
    assert not mav.vel


def test_pos_goes_over_the_pad():
    mav, vis, s = setup(yaw=math.pi / 2)        # facing east
    s.select("pos", 1.0)
    see_pad(vis, 0.10, 0.0, stamp=1.0)          # pad 10 cm ahead = 10 cm east
    s.tick()
    n, e, _, _ = mav.pos[-1]
    assert abs(n) < 1e-6 and abs(e - 0.10) < 1e-6


def test_pos_reacquired_pad_target_walks_not_jumps():
    mav, vis, s = setup()                       # facing north
    s.select("pos", 1.0)
    see_pad(vis, 0.0, 0.0, stamp=1.0)
    s.tick()                                    # first fix: target at once on the pad (0, 0)
    see_pad(vis, 0.17, 0.0, stamp=2.0)          # re-acquired 17 cm away (estimate jumped)
    s.tick()
    see_pad(vis, 0.17, 0.0, stamp=3.0)
    s.tick()
    see_pad(vis, 0.17, 0.0, stamp=4.0)
    s.tick()
    n, e, _, _ = mav.pos[-1]
    assert n < 0.06, n                          # no 17 cm kick in one go
    assert abs(e) < 1e-6
    s._pos["t_xy"] -= 0.5                       # half a second later it has walked further
    see_pad(vis, 0.17, 0.0, stamp=5.0)
    s.tick()
    assert mav.pos[-1][0] > n


def test_pos_target_never_far():
    mav, vis, s = setup()
    s.select("pos", 1.0)
    see_pad(vis, 2.0, 0.0, stamp=1.0)
    s.tick()
    n, e, _, _ = mav.pos[-1]
    assert abs(math.hypot(n, e) - s.p.pos_max_offset_m) < 1e-6


def test_pos_height_follows_rising_platform_rate_limited():
    mav, vis, s = setup(d=-1.0, h=0.60)
    s.select("pos", 0.60)
    t = time.monotonic()
    s.tick(now=t)
    d0 = mav.pos[-1][2]
    vis.ls["h_m"], vis.ls["t"] = 0.20, time.monotonic()   # platform rose 40 cm: too close
    s.tick(now=t + 0.1)
    d1 = mav.pos[-1][2]
    assert d1 < d0                                          # target moves UP (more negative down)
    assert abs((d0 - d1) - s.p.pos_vz_max * 0.1) < 1e-6     # at most pos_vz_max


def test_pos_height_slows_near_target():
    mav, vis, s = setup(d=-1.0, h=0.45)
    s.select("pos", 0.40)
    t = time.monotonic()
    s.tick(now=t)
    d0 = mav.pos[-1][2]
    s.tick(now=t + 0.1)
    step = mav.pos[-1][2] - d0                           # 5 cm high -> 0.6*0.05 = 3 cm/s
    assert 0 < step < s.p.pos_vz_max * 0.1 * 0.5


def test_pos_no_integral_windup_while_far():
    mav, vis, s = setup(d=-1.25, h=1.25)
    s.select("pos", 0.40)
    t = time.monotonic()
    for i in range(50):                       # 5 s still 85 cm too high (descending)
        vis.ls["t"] = time.monotonic()
        s.tick(now=t + 0.1 * i)
    assert s._pos["zi"] == 0.0


def test_pos_follows_ekf_height_reset():
    mav, vis, s = setup(d=-1.0, h=0.40)
    s.select("pos", 0.40)
    t = time.monotonic()
    s.tick(now=t)
    d0 = mav.pos[-1][2]
    # heightsrc lidar: EKF z jumps 50 cm (now height above the table), drone did not move
    mav.state.put("LOCAL_POSITION_NED", {"x": 0, "y": 0, "z": -0.5, "vx": 0, "vy": 0, "vz": 0})
    vis.ls["t"] = time.monotonic()
    s.tick(now=t + 0.1)
    assert abs(mav.pos[-1][2] - (d0 + 0.5)) < 0.01


def _sim_platform(s, mav, vis, v_plat, secs=10.0, dt=0.05, tau=0.5):
    """Drone follows the target down-position with a first-order lag; platform moves v_plat up."""
    d, plat, t0 = -1.0, 0.40, time.monotonic()
    errs = []
    for i in range(int(secs / dt)):
        now = t0 + i * dt
        plat_i = plat + v_plat * i * dt                 # platform top altitude (EKF frame)
        tgt = mav.pos[-1][2] if mav.pos else d
        vz = (tgt - d) / tau
        d += vz * dt
        mav.state.put("LOCAL_POSITION_NED", {"x": 0, "y": 0, "z": d, "vx": 0, "vy": 0, "vz": vz})
        mav.state.pk["LOCAL_POSITION_NED"] = (mav.state.pk["LOCAL_POSITION_NED"][0], 1000.0 + i * dt)
        vis.ls["h_m"], vis.ls["t"] = (-d) - plat_i, now
        see_pad(vis, 0.0, 0.0, stamp=1.0 + i)            # a new camera frame every step
        s.tick(now=now)
        errs.append(vis.ls["h_m"] - s.pos_h)
    return errs


def test_pos_feedforward_follows_platform_8cms():
    mav, vis, s = setup(d=-1.0, h=0.60)
    s.p.pos_lpn_max_age_s = 1e12                       # sim timestamps
    s.select("pos", 0.60)
    errs = _sim_platform(s, mav, vis, 0.08)
    lag = max(abs(e) for e in errs[-60:])             # last 3 s
    s2 = setup(d=-1.0, h=0.60)
    s2[2].p.pos_lpn_max_age_s, s2[2].p.pos_ff_gain = 1e9, 0.0
    s2[2].select("pos", 0.60)
    lag_p = max(abs(e) for e in _sim_platform(s2[2], s2[0], s2[1], 0.08)[-60:])
    assert lag < 0.06 and lag < lag_p * 0.6, (lag, lag_p)


def test_pos_feedforward_quiet_when_still():
    mav, vis, s = setup(d=-1.0, h=0.60)
    s.p.pos_lpn_max_age_s = 1e12
    s.select("pos", 0.60)
    errs = _sim_platform(s, mav, vis, 0.0)
    assert max(abs(e) for e in errs) < 0.02 and abs(s._pos.get("vp", 0.0)) < s.p.pos_ff_dead


def test_pos_soft_descent_to_floor_relative_to_rising_table():
    mav, vis, s = setup(d=-1.0, h=0.60)
    s.p.pos_lpn_max_age_s = 1e12
    s.select("pos", 0.60)
    s.tick(now=time.monotonic())
    ok, _ = s.pos_descend(0.20)
    assert ok
    vis.ls["err_m"] = 0.01
    errs = _sim_platform(s, mav, vis, 0.05, secs=20.0)   # table rising 5 cm/s the whole time
    assert abs(s.pos_h - 0.20) < 1e-6                     # reached the floor above the pad
    assert abs(vis.ls["h_m"] - 0.20) < 0.04               # and the drone really sits there
    assert min(errs) > -0.05                              # never more than 5 cm below the wanted height


def test_pos_soft_descent_waits_for_centre():
    mav, vis, s = setup(d=-1.0, h=0.60)
    s.select("pos", 0.60)
    s.tick(now=time.monotonic())
    s.pos_descend()
    vis.ls["err_m"] = 0.12                                # off the pad: no descent
    t = time.monotonic()
    for i in range(20):
        vis.ls["t"] = time.monotonic()
        s.tick(now=t + 0.1 * (i + 1))
    assert s.pos_h == 0.60
    s.select("pos", 0.50)                                 # typed height cancels it
    assert s.pos_down is None


def test_pos_soft_descent_takes_measured_height_when_already_low():
    # 20:12 glide: h 0.40-0.50 m while pos_h sat at 0.55-0.60, the descent never caught up
    mav, vis, s = setup(d=-1.0, h=0.47)
    s.select("pos", 0.60)
    s.tick(now=time.monotonic())
    s.pos_descend(0.45)
    vis.ls["err_m"] = 0.06                                # under the new 8 cm gate
    t = time.monotonic()
    vis.ls["t"] = t + 0.1
    s.tick(now=t + 0.1)
    assert abs(s.pos_h - 0.47) < 1e-6                     # jumped to where it is, not 0.597


def test_pos_low_integral_works_outside_the_narrow_band():
    mav, vis, s = setup(d=-1.0, h=0.50)                   # 10 cm under 60: too low
    s.select("pos", 0.60)
    t = time.monotonic()
    see_pad(vis, 0.0, 0.0, stamp=1.0)
    for i in range(20):
        see_pad(vis, 0.0, 0.0, stamp=1.0 + i)
        vis.ls["t"] = t + 0.1 * i
        s.tick(now=t + 0.1 * i)
    assert s._pos["zi"] < -0.04                           # integrating upward
    mav2, vis2, s2 = setup(d=-1.0, h=0.70)                # 10 cm too HIGH: no integral (windup guard)
    s2.select("pos", 0.60)
    see_pad(vis2, 0.0, 0.0, stamp=1.0)
    for i in range(10):
        see_pad(vis2, 0.0, 0.0, stamp=1.0 + i)
        vis2.ls["t"] = t + 0.1 * i
        s2.tick(now=t + 0.1 * i)
    assert s2._pos["zi"] == 0.0


def test_pos_too_low_climbs_back_faster_than_it_descends():
    rates = []
    for h in (0.33, 0.57):                                # 12 cm under / over 45 cm
        mav, vis, s = setup(d=-1.0, h=h)
        s.select("pos", 0.45)
        t = time.monotonic()
        see_pad(vis, 0.0, 0.0, stamp=1.0)
        s.tick(now=t)
        d0 = mav.pos[-1][2]
        see_pad(vis, 0.0, 0.0, stamp=2.0)
        vis.ls["t"] = t + 0.1
        s.tick(now=t + 0.1)
        rates.append(abs(mav.pos[-1][2] - d0) / 0.1)
    assert rates[0] > 1.5 * rates[1]                      # up ~14 cm/s, down ~7 cm/s
    assert rates[0] <= 0.15 + 1e-6                        # still capped at pos_vz_max


def test_pos_pad_lost_climbs_and_ignores_lidar():
    mav, vis, s = setup(d=-0.5, h=0.40)
    s.select("pos", 0.40)
    t = time.monotonic()
    see_pad(vis, 0.0, 0.0, stamp=1.0)
    s.tick(now=t)
    d_lost = mav.pos[-1][2]
    vis.pt["detected"] = False                       # pad gone; lidar now sees the floor (1.2 m)
    for i in range(1, 100):                          # 10 s
        vis.ls["h_m"], vis.ls["t"] = 1.2, time.monotonic()
        s.tick(now=t + 0.1 * i)
    d_end = mav.pos[-1][2]
    assert abs((d_lost - d_end) - s.p.pos_lost_climb_max) < 1e-6   # climbed 25 cm, not down
    see_pad(vis, 0.0, 0.0, stamp=2.0)
    vis.ls["h_m"] = 0.65
    s.tick(now=t + 10.1)
    assert s._pos["lost_d"] is None


def test_pos_never_seen_pad_holds_height_on_lidar_floor():
    mav, vis, s = setup(d=-1.3, h=1.3, pad=False)    # no pad in view, lidar sees the floor
    s.select("pos", 0.60)
    t = time.monotonic()
    s.tick(now=t)
    d0 = mav.pos[-1][2]
    for i in range(1, 40):
        vis.ls["t"] = time.monotonic()
        s.tick(now=t + 0.1 * i)
    assert abs(mav.pos[-1][2] - d0) < 1e-9            # no descent without the marker


def test_pos_brakes_without_ekf_position():
    mav, vis, s = setup()
    s.select("pos", 0.6)
    mav.state.put("LOCAL_POSITION_NED", {"x": 0, "y": 0, "z": -1, "vx": 0, "vy": 0, "vz": 0}, age=2.0)
    s.tick()
    assert mav.vel[-1] == (0.0, 0.0, 0.0) and not mav.pos


def test_pos_height_change_keeps_target():
    mav, vis, s = setup()
    s.select("pos", 0.6)
    see_pad(vis, 0.1, 0.0, stamp=1.0)
    s.tick()
    ok, _ = s.select("pos", 0.5)
    assert ok and s.pos_h == 0.5 and s._pos is not None and s.pad_locator.est is not None


def test_pos_refused_out_of_range():
    mav, vis, s = setup()
    ok, why = s.select("pos", 2.0)
    assert not ok and "height" in why


def test_pos_pad_lost_low_lidar_climbs_not_sinks():
    # 19:59 condor: pad lost at 49 cm, the EKF/baro frame drifted and the drone sank to 18 cm
    mav, vis, s = setup(d=-0.5, h=0.45)
    s.select("pos", 0.60)
    t = time.monotonic()
    see_pad(vis, 0.0, 0.0, stamp=1.0)
    s.tick(now=t)
    vis.pt["detected"] = False
    for i in range(1, 21):                           # 2 s, EKF d stays -0.5, lidar says 20 cm
        vis.ls["h_m"], vis.ls["t"] = 0.20, t + 0.1 * i
        s.tick(now=t + 0.1 * i)
    d_end = mav.pos[-1][2]
    assert d_end < -0.5 - 0.25                       # target well above where the EKF is
    assert d_end >= -0.5 - 0.15 - 2.0 * s.p.pos_vz_max - 1e-6


if __name__ == "__main__":
    for name, fn in list(globals().items()):
        if name.startswith("test_"):
            fn()
            print("ok", name)
