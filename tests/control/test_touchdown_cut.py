"""Motor cut at touchdown in LAND.  python3 tests/control/test_touchdown_cut.py"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from src.logic.control.touchdown_cut import TouchdownCut, MODE_LAND  # noqa: E402

DT = 0.05   # sensor feed 20 Hz
GUIDED = 4


def run(td, steps, t0=0.0):
    """steps: list of (armed, mode, lidar, pad_seen). Returns times at which a disarm is sent."""
    out, t = [], t0
    for armed, mode, lidar, pad in steps:
        if pad:
            td.pad_seen(t)
        if td.step(t, armed, mode, lidar, t):
            out.append(round(t, 2))
        t += DT
    return out, t


def landing(descent=0.2, start_h=0.45, ground=0.09, rest_s=1.0, pad_until_h=0.13, mode=MODE_LAND):
    steps, h = [], start_h
    while h > ground:
        steps.append((True, mode, h, h > pad_until_h))
        h -= descent * DT
    steps += [(True, mode, ground + 0.003 * (i % 2), False) for i in range(int(rest_s / DT))]
    return steps


def quiet():
    return TouchdownCut(log=lambda *_: None)


def test_cuts_shortly_after_touchdown():
    td = quiet()
    steps = landing()
    touch = next(i for i, s in enumerate(steps) if s[2] <= 0.09 + 0.004) * DT
    fired, _ = run(td, steps)
    assert fired, td.last_reason
    assert touch < fired[0] <= touch + 0.45, (touch, fired)   # well inside ArduPilot's ~1 s
    assert len(fired) == 3                                     # first + 2 retries, still armed


def test_no_cut_while_descending_low():
    td = quiet()
    steps = [(True, MODE_LAND, 0.13 - 0.2 * DT * i, True) for i in range(5)]   # 0.13 -> 0.09 m in the air
    steps = [(True, MODE_LAND, 0.45, True)] * 30 + steps
    fired, _ = run(td, steps)
    assert not fired


def test_slow_descent_not_cut_in_air():
    td = quiet()
    steps = [(True, MODE_LAND, 0.40, True)] * 30
    steps += [(True, MODE_LAND, 0.20 - 0.1 * DT * i, True) for i in range(8)]   # 0.1 m/s, 20 -> 16 cm
    fired, _ = run(td, steps)
    assert not fired


def test_only_in_land():
    td = quiet()
    fired, _ = run(td, landing(mode=GUIDED))
    assert not fired and td.last_reason == "not LAND"


def test_needs_pad_seen():
    td = quiet()
    steps = [(a, m, h, False) for a, m, h, _ in landing()]
    fired, _ = run(td, steps)
    assert not fired and td.last_reason == "pad not seen recently"


def test_pad_seen_too_long_ago():
    td = quiet()
    steps = landing(rest_s=0.0) + [(True, MODE_LAND, 0.09, False)] * 40   # pad lost 2 s
    steps = steps[:len(steps) - 40] + [(True, MODE_LAND, 0.30, False)] * 40 + [(True, MODE_LAND, 0.09, False)] * 10
    fired, _ = run(td, steps)
    assert not fired


def test_resting_high_not_cut():
    td = quiet()
    steps = [(True, MODE_LAND, 0.40, True)] * 30 + [(True, MODE_LAND, 0.16, True)] * 20
    fired, _ = run(td, steps)
    assert not fired and "> 13" in td.last_reason


def test_land_just_selected_on_ground_waits():
    td = quiet()
    steps = [(True, MODE_LAND, 0.09, True)] * 15     # 0.75 s < min_land_s
    fired, _ = run(td, steps)
    assert not fired


def test_off():
    td = quiet()
    td.enabled = False
    fired, _ = run(td, landing())
    assert not fired and "OFF" in td.status()


def test_stale_lidar_no_cut():
    td = quiet()
    steps = landing()
    t, fired = 0.0, []
    for armed, mode, lidar, pad in steps:
        if pad:
            td.pad_seen(t)
        if td.step(t, armed, mode, lidar, 0.0 if lidar <= 0.1 else t):   # lidar frozen near ground
            fired.append(t)
        t += DT
    assert not fired


def test_once_per_arming_then_reset():
    td = quiet()
    fired, t = run(td, landing())
    assert len(fired) == 3
    more, t = run(td, [(True, MODE_LAND, 0.09, True)] * 20, t)
    assert not more                                     # no new cut while still armed
    run(td, [(False, MODE_LAND, 0.09, False)], t)        # disarmed -> rearmed
    fired2, _ = run(td, landing(), t + 1)
    assert len(fired2) == 3


if __name__ == "__main__":
    n = 0
    for name, fn in list(globals().items()):
        if name.startswith("test_") and callable(fn):
            fn()
            n += 1
            print("ok", name)
    print(f"{n} passed")
