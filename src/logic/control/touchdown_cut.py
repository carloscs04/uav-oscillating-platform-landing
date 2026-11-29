"""Motor cut at touchdown in LAND (precision landing on the pad).

ArduPilot's land detector needs ~1 s without movement before it disarms. On the table, with
the marker out of view (< ~13 cm) and the flow unusable on the ground, the drone skated
sideways at ~20 cm/s and fell off the table (flights 20:33 and 20:46, 2026-11-29) before that
second passed. The Pi sees the touchdown earlier: the lidar sits at the ground clearance
(RNGFND1_GNDCLR 0.09 m) and stops changing. Then it force-disarms (the normal disarm is
refused while the Pixhawk still thinks it is flying).

Conservative, it fires only when ALL hold:
  - armed, flight mode LAND (the pilot chose it) for at least min_land_s
  - the pad was seen by the camera in the last pad_recent_s (we were descending onto it)
  - every lidar sample of the last still_s is <= max_h_m (ground clearance + 4 cm)
    and they span <= still_span_m (a 0.2 m/s descent moves 6 cm in 0.3 s: no cut in the air)
Once per arming. Never changes the flight mode.
"""
from collections import deque
from dataclasses import dataclass

MODE_LAND = 9


@dataclass
class TouchdownParams:
    max_h_m: float = 0.13          # RNGFND1_GNDCLR 0.09 + 4 cm
    still_s: float = 0.3
    still_span_m: float = 0.02
    min_samples: int = 4
    min_land_s: float = 1.0
    pad_recent_s: float = 1.5
    lidar_max_age_s: float = 0.2
    retry_s: float = 0.15
    retries: int = 3


class TouchdownCut:
    def __init__(self, params: TouchdownParams = None, log=print):
        self.p = params or TouchdownParams()
        self.enabled = True
        self._log = log
        self._buf = deque()
        self._land_since = None
        self._pad_t = None
        self._fired_t = None
        self._sent = 0
        self.last_reason = "idle"
        self.fired_count = 0

    def reset(self):
        self._buf.clear()
        self._land_since = None
        self._fired_t = None
        self._sent = 0

    def pad_seen(self, t):
        self._pad_t = t

    def step(self, now, armed, mode, lidar_m, lidar_t=None):
        """Returns True when a force-disarm must be sent now (also for the retries)."""
        if not armed:
            if self._fired_t is not None:
                self._log(f"[TOUCHDOWN] disarmed {now - self._fired_t:.2f} s after the cut")
            self.reset()
            self.last_reason = "disarmed"
            return False
        if self._fired_t is not None:            # already cut: retry until the Pixhawk disarms
            if self._sent < self.p.retries and now - self._fired_t >= self._sent * self.p.retry_s:
                self._sent += 1
                return True
            return False
        if not self.enabled:
            self.last_reason = "off"
            return False
        if mode != MODE_LAND:
            self._land_since = None
            self._buf.clear()
            self.last_reason = "not LAND"
            return False
        if self._land_since is None:
            self._land_since = now
        fresh = lidar_m is not None and (lidar_t is None or now - lidar_t <= self.p.lidar_max_age_s)
        if fresh:
            self._buf.append((now, float(lidar_m)))
        else:
            self._buf.clear()
        while self._buf and now - self._buf[0][0] > self.p.still_s:
            self._buf.popleft()
        if now - self._land_since < self.p.min_land_s:
            self.last_reason = "LAND just started"
            return False
        if self._pad_t is None or now - self._pad_t > self.p.pad_recent_s:
            self.last_reason = "pad not seen recently"
            return False
        if not fresh:
            self.last_reason = "no lidar"
            return False
        hs = [h for _, h in self._buf]
        if (len(hs) < self.p.min_samples or now - self._buf[0][0] < self.p.still_s * 0.8):
            self.last_reason = "collecting"
            return False
        if max(hs) > self.p.max_h_m:
            self.last_reason = f"lidar {max(hs) * 100:.0f} cm > {self.p.max_h_m * 100:.0f}"
            return False
        span = max(hs) - min(hs)
        if span > self.p.still_span_m:
            self.last_reason = f"still moving ({span * 100:.1f} cm)"
            return False
        self._fired_t, self._sent = now, 1
        self.fired_count += 1
        self.last_reason = "CUT"
        self._log(f"[TOUCHDOWN] on the pad: lidar {min(hs) * 100:.1f}-{max(hs) * 100:.1f} cm for "
                  f"{now - self._buf[0][0]:.2f} s, pad seen {now - self._pad_t:.2f} s ago -> FORCE DISARM")
        return True

    def status(self):
        return (f"touchcut {'ON' if self.enabled else 'OFF'}: {self.last_reason} "
                f"(cuts {self.fired_count}; LAND + pad seen <{self.p.pad_recent_s:.1f} s + lidar "
                f"<={self.p.max_h_m * 100:.0f} cm still {self.p.still_s:.1f} s)")

