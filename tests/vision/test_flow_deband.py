"""Lamp flicker bands (fixed in the image) must not hide vertical motion.
Run: PYTHONPATH=. python3 tests/vision/test_flow_deband.py"""
import cv2
import numpy as np

from src.logic.vision.optical_flow import OpticalFlowEstimator

W, H, F = 640, 360, 654.0


def _floor(seed=4):
    rng = np.random.default_rng(seed)
    tex = (rng.random((60, 100)) * 120 + 70).astype(np.uint8)
    return cv2.GaussianBlur(cv2.resize(tex, (W, H * 3), interpolation=cv2.INTER_NEAREST), (5, 5), 0)


def _bands(period=120.0, depth=45.0, phase=0.0):
    rows = np.arange(H, dtype=np.float32)
    return (depth * np.sin(2 * np.pi * rows / period + phase))[:, None]


def _gain(deband, axis):
    floor = _floor()
    est = OpticalFlowEstimator(native_resolution=(W, H), focal_px=(F, F), principal_px=(326.0, 160.0),
                               deband_rows=deband, smoothing=1.0)
    shift, step, seen = 0.0, 4.0, []
    for i in range(60):
        step_i = step if (i // 10) % 2 == 0 else -step
        shift += step_i
        y0 = int(H + (shift if axis == "y" else 0))
        x0 = int(shift) if axis == "x" else 0
        frame = np.roll(floor[y0:y0 + H], x0, axis=1).astype(np.float32) + _bands(phase=0.3 * i)
        r = est.update(np.clip(frame, 0, 255).astype(np.uint8), i / 30.0)
        if r is not None and i > 1:
            seen.append((r["px_dy"] if axis == "y" else r["px_dx"], -step_i if axis == "y" else step_i))
    s = np.array(seen)
    # |gain| of the measured image motion (work-image pixels) against the true motion
    return abs(float(np.sum(s[:, 0] * s[:, 1]) / np.sum(s[:, 1] ** 2))) / est.scale


def test_vertical_motion_seen_through_flicker_bands():
    g = _gain(True, "y")
    assert 0.8 < g < 1.2, g


def test_bands_hide_vertical_motion_without_deband():
    assert _gain(False, "y") < 0.6       # the failure seen on 2026-12-02


def test_horizontal_unaffected():
    assert 0.8 < _gain(True, "x") < 1.2


if __name__ == "__main__":
    for name, fn in list(globals().items()):
        if name.startswith("test_"):
            fn()
            print("ok", name)
