"""GUIDED velocity sender: sends the landing law output to the Pixhawk, with interlocks.

The law (landing_law.py) runs every camera frame in camera_node and publishes its output
in VisionState.landing_shadow. This sender reads it at a fixed rate and sends it as a
BODY-frame velocity setpoint (forward / right / down) ONLY when all of these hold:

    1. the pilot started the mission and selected a stage (panel button or `landshadow`), which
       is refused unless the drone is armed, flying and already in GUIDED;
    2. the Pixhawk is armed and its last HEARTBEAT (recent) says GUIDED;
    3. the law output is fresh (camera thread alive).

It NEVER changes the flight mode. Leaving GUIDED (pilot switch, LAND on channel 7, failsafe,
disarm or lost heartbeat) disarms the sender: a stage must be selected again for the next GUIDED.
In GUIDED with a stale law output it sends zero velocity (brake). If the link drops, the
Pixhawk itself stops after ~3 s without setpoints.

Stages (what the law is allowed to do):
    align    horizontal only, v_down = 0 (first flight: check directions and gains)
    descend  (APPROACH) also descends, but never below approach_h (0.35-1.0 m, default floor_h):
             there it holds height, centred.
    land     the whole landing in GUIDED: no floor, it only descends with the xy error below
             5 cm (blind below the law's commit_h) and the motors are disarmed once it has really stopped on the ground
             (law in TOUCHDOWN, lidar below disarm_h and steady for disarm_after_s).
    stop     holds in GUIDED with zero velocity; the sticks do nothing until the pilot leaves
             GUIDED with channel 5.
    pos      POSITION HOLD (2026-11-28): no velocities. The Pi sends a POSITION target in the
             Pixhawk's EKF frame (LOCAL_NED): north/east = the pad (PadLocator: camera offset +
             EKF position at the frame time, filtered), down = whatever keeps the measured height
             above the pad at pos_h (moves at most pos_vz_max, so a rising platform is followed).
             The Pixhawk's own position loop (the one LAND/LOITER use) does the control. Pad not
             seen: keeps the last target. Heading held at the value when the stage started.

Stage buttons work on their own (no START needed), only while armed, flying and in GUIDED.

Mission: START MISSION (mission_start) runs the whole sequence with no more buttons:
    1. ALIGN at the current height until the law is aligned (leaves ALIGN)
    2. APPROACH to auto_h1 (70 cm), then stay there auto_hold1_s (15 s)
    3. APPROACH to auto_h2 (40 cm), then stay there auto_hold2_s (15 s)
    4. wait there until the xy error is <= auto_td_err (2.5 cm) for auto_td_hold_s
    5. TOUCHDOWN (the same precise land stage) and motors off on the ground
Any stage button or STOP MISSION ends the sequence (STOP keeps the current stage;
from TOUCHDOWN it goes back to APPROACH 35 cm). Leaving GUIDED ends it.
"""

import math
import threading
import time
from dataclasses import dataclass, fields

from src.logic.control.pad_locator import PadLocator

GUIDED = 4                      # ArduCopter custom_mode
STAGES = ("align", "descend", "land", "stop", "pos")
POS_H_MIN_M, POS_H_MAX_M = 0.30, 1.50
POS_DOWN_MIN_M = 0.15                   # soft descent never goes below this (camera still sees the pad)
APPROACH_MIN_M, APPROACH_MAX_M = 0.35, 1.0
STAGE_ALIASES = {"acercar": "descend", "approach": "descend", "touchdown": "land", "hold": "stop",
                 "poshold": "pos", "position": "pos"}


@dataclass
class SenderParams:
    rate_hz: float = 10.0
    v_xy_max: float = 0.20      # m/s, on top of the law's own v_max
    v_down_max: float = 0.30    # m/s (0.15 until 2026-11-25 23:09: the land law's touch drop is 0.30 m/s,
                                # 0.25 -> 0.13 m; the other phases still ask <= 0.15)
    v_up_max: float = 0.15      # m/s
    law_max_age_s: float = 0.30
    hb_max_age_s: float = 1.5
    floor_h: float = 0.35       # descend stage: no descent below this lidar height, m
    min_flight_h: float = 0.15  # START and stages refused below this lidar height, m
    disarm_h: float = 0.14      # land stage: motors off only below this lidar height, m
    disarm_after_s: float = 0.6 # ... continuously for this long (2026-11-24 21:53: with 1.5 s /
                                #     3 cm it sat 0.9 s on the pad, kept settling 9-12 cm and the
                                #     Pixhawk tipped it over before the timer completed)
    disarm_band_m: float = 0.05 # ... with the height moving less than this (not still descending)
    hold_kp: float = 0.6        # height hold with the lidar (stop/align/approach floor): m/s per m
    hold_v_max: float = 0.08    # ... at most this up or down, m/s
    hold_deadband: float = 0.02 # ... no correction inside this band, m
    land_hold_kp: float = 1.2   # FINAL waiting for the error: stiffer hold (19:22 flight sank
    land_hold_v_max: float = 0.15  # 0.29 -> 0.17 m while the soft hold asked only -2..-8 cm/s)
                                # (flight 2026-11-23: with v_down = 0 the drone sank 0.6 -> 0.15 m)
    # START MISSION sequence
    auto_h1: float = 0.70       # first approach height, m
    auto_hold1_s: float = 15.0  # (25 until 2026-11-25) ... time there once arrived, s
    auto_h2: float = 0.40       # second approach height (0.35-0.50), m
    auto_hold2_s: float = 15.0  # (30 until 2026-11-25) ... time there once arrived, s
    auto_arrive_m: float = 0.03 # arrived = lidar within this of the approach height, m
    auto_td_err: float = 0.025  # TOUCHDOWN starts only with the xy error at or below this, m
    auto_td_hold_s: float = 0.5 # ... continuously for this long, s
    # POSITION HOLD stage (pos): Pi position targets, Pixhawk position loop
    pos_h: float = 0.60         # default height above the pad, m
    pos_vz_max: float = 0.15    # the height target moves at most this fast, m/s
    pos_vz_gain: float = 0.6    # ...and at most this x |height error| (slows near the height:
                                # 17:17 it overshot 40 cm to 29 cm twice at full 15 cm/s), 1/s
    pos_vz_gain_low: float = 1.2  # ...but when too LOW climb back faster (only ever moves the target
                                # UP, away from the table): 21:20 albatross sat 10-14 cm under 45 cm
                                # for 6 s with the pad in view; near the table the baro/EKF height
                                # creeps up 2-4 cm/s against the lidar and 0.6 x 12 cm = 7 cm/s
                                # barely beat it, 1/s
    pos_vz_min: float = 0.02    # but never slower than this, m/s
    pos_down_rate: float = 0.03  # soft descent: the height above the PAD drops this fast, m/s
                                # (relative to the pad: a rising table is followed, never hit)
    pos_down_floor: float = 0.45  # ...down to this, then holds there until the pilot sends land, m
                                # (20 until 17:58, 30 until 20:43: below ~0.45 m the Pi xy hold swings
                                # +-10 cm and lost the pad at 0.32 m, then drifted off the table; LAND+PLND
                                # did 0.4-0.2 m at 2 cm mean in 20:33, so it takes over from 45 cm)
    pos_down_err: float = 0.08  # ...and descends only while the pad xy error is below this, m
                                # (5 until 20:12: the HOLD xy swing kept the error 6-13 cm, the
                                # target crawled 60 -> 52 cm in 12 s; at 50 cm the marker is lost
                                # only past ~11 cm sideways)
    pos_lost_s: float = 0.3     # pad not seen this long (after it was seen): lost
    pos_lost_climb: float = 0.05  # ...then climb this fast in the EKF frame to see it again, m/s
    pos_lost_climb_max: float = 0.25  # ...at most this above where it was lost, m. No lidar height
    pos_min_h: float = 0.35     # without the pad in view the lidar still guards the bottom: below
                                # this height the target only goes UP (pos_vz_max). 19:59 (condor):
                                # pad lost at 49 cm, the climb in the baro/EKF frame still sank to
                                # 18 cm. A lidar seeing the floor past the table reads more: no effect
                                # meanwhile: 17:58 the pad was lost 9 s at 0.37 m, the drone drifted
                                # off it, z kept following the lidar and it sank to 0.20 m
    pos_ff_gain: float = 0.8    # platform vertical speed feed-forward: the target also moves at
                                # this x the estimated platform speed (a table rising at 8 cm/s
                                # left the P-only target ~13 cm behind), 0 = off
    pos_ff_tau_s: float = 0.8   # low-pass on that speed estimate, s
    pos_ff_max: float = 0.12    # feed-forward limit, m/s
    pos_ff_step: float = 0.5    # faster than this between camera frames = a jump, ignored, m/s
    pos_ff_dead: float = 0.02   # below this the platform is taken as still (baro noise), m/s
    pos_z_reset_m: float = 0.12  # EKF z jump larger than this between packets = height source reset
    pos_z_deadband: float = 0.01  # no height correction inside this band, m
    pos_z_ki: float = 0.3       # integral on the measured-height error (removes the steady offset:
                                # 2026-11-28 16:41 it sat 8-15 cm under 45 cm for 30 s), 1/s
    pos_z_i_max: float = 0.25   # integral limit, m
    pos_z_i_band: float = 0.05  # integrate only when this close to the height (16:53: poshold 40
                                # from 1.25 m wound up during the descent and it sank to 0.20 m), m
    pos_z_i_band_low: float = 0.15  # ...but when too LOW integrate up to this far: winding up only
                                # pushes up (20:12: sat 7-12 cm under 60 cm for 9 s, outside 5 cm)
    pos_pad_max_age_s: float = 1.0  # pad estimate older than this: keep the last target
    pos_max_offset_m: float = 0.50  # never put the xy target farther than this from the drone, m
    pos_xy_rate: float = 0.06   # after the first pad fix the xy target moves at most this fast
                                # (no kick when the pad is re-acquired), m/s; 0 = off
    pos_lpn_max_age_s: float = 0.5  # LOCAL_POSITION_NED / ATTITUDE older than this: brake

    @classmethod
    def from_dict(cls, d):
        names = {f.name for f in fields(cls)}
        return cls(**{k: float(v) for k, v in (d or {}).items() if k in names})


class GuidedSender:
    def __init__(self, mavlink, vision_state, params=None, log=None, start_thread=True):
        self.mav = mavlink              # MAVLinkManager: .state (VehicleState), .send_velocity_body
        self.vision_state = vision_state
        self.p = params or SenderParams()
        self._log = log or (lambda msg, level="INFO": print(f"[GUIDED_SENDER] {msg}"))
        self._lock = threading.Lock()
        self.stage = None               # None = disarmed (shadow only)
        self.mission = False            # START MISSION sequence running
        self.auto_step = None           # sequence step name, or None
        self._auto_since = None         # arrival / error-ok time for the current step
        self.approach_h = self.p.floor_h  # APPROACH target height, m
        self._td_since = None           # touchdown confirmation window
        self._td_min = self._td_max = 0.0
        self._last_disarm_tx = None
        self._hold_h, self._hold_stage = None, None   # height latched for stop/align
        self.in_guided = False
        self.last = {"sent": False, "v_fwd": 0.0, "v_right": 0.0, "v_down": 0.0,
                     "reason": "disarmed", "t": None}
        self.sent_count = 0
        self.pos_h = self.p.pos_h       # POSITION HOLD height above the pad, m
        self.pos_down = None            # soft descent floor (m) while it runs, else None
        self._pos = None                # POSITION HOLD state: target n/e/d, yaw, last frame stamp
        self.pad_locator = PadLocator()
        self.on_activate = None         # called when GUIDED starts (resets the law: its timers
        self._running = False           # must not run out while the pilot is still in LOITER)
        if start_thread:
            self.start()

    # ------------------------------------------------------------- control
    def start(self):
        if self._running:
            return
        self._running = True
        threading.Thread(target=self._loop, name="GuidedSender", daemon=True).start()

    def stop(self):
        self._running = False

    def arm(self, stage):
        stage = (stage or "").lower()
        stage = STAGE_ALIASES.get(stage, stage)
        if stage not in STAGES:
            return False, f"stage must be one of {STAGES}"
        guided, _why = self._guided_now()
        with self._lock:
            self.stage = stage
            if not guided:
                self.last.update(sent=False, reason="armed: waiting for GUIDED")
        if guided:
            return True, f"{stage} active in GUIDED. Leave GUIDED with ch5 to take control."
        return True, f"armed ({stage}). Flip ch5 to GUIDED to start; leaving GUIDED disarms it."

    def flight_check(self):
        """(ok, reason): the Pixhawk is linked, armed and in GUIDED, and the drone is in the air."""
        st = getattr(self.mav, "state", None)
        if st is None or not hasattr(st, "get_packet_with_time"):
            return False, "no MAVLink state"
        hb, hb_t = st.get_packet_with_time("HEARTBEAT")
        if not hb or hb_t is None or time.time() - hb_t > self.p.hb_max_age_s:
            return False, "no Pixhawk heartbeat"
        if not (int(hb.get("base_mode", 0)) & 128):
            return False, "drone is not armed"
        if int(hb.get("custom_mode", -1)) != GUIDED:
            return False, "not in GUIDED (flip ch5)"
        ls = self.vision_state.get_landing_shadow() if self.vision_state else {}
        t, h = ls.get("t"), ls.get("h_m")
        if t is None or time.monotonic() - t > self.p.law_max_age_s:
            return False, "no camera/landing law data"
        if h is None:
            return False, "no lidar height"
        if h < self.p.min_flight_h:
            return False, f"drone is not flying (lidar {h * 100:.0f} cm)"
        return True, ""

    def mission_start(self):
        ok, why = self.flight_check()
        if not ok:
            return False, why
        with self._lock:
            self.mission = True
            self.auto_step, self._auto_since = "align", None
        self._log("MISSION: 1/4 ALIGN at this height", "OK")
        return self.arm("align")

    def _cancel_auto(self):
        with self._lock:
            self.mission, self.auto_step, self._auto_since = False, None, None

    def mission_stop(self):
        """Ends the sequence and keeps the stage it was in: ALIGN stays aligning, APPROACH stays
        at its height, TOUCHDOWN goes back to APPROACH floor_h (35 cm, climbs if lower) like
        switching TOUCHDOWN off. Returns the stage left active. Outside GUIDED it cancels."""
        self._cancel_auto()
        if not self._guided_now()[0]:
            self.disarm("pilot")
            return None
        if self.stage == "land":
            self.approach_h = self.p.floor_h
            self.arm("descend")
        elif self.stage not in ("align", "descend"):
            self.arm("stop")
        return self.stage

    def select(self, stage, approach_h=None):
        """A stage button, on its own (ends a running START MISSION sequence). Only while the
        drone is armed, flying and in GUIDED."""
        name = STAGE_ALIASES.get((stage or "").lower(), (stage or "").lower())
        if name != "stop" and self.stage not in ("align", "descend", "land"):  # never block a step back
            ok, why = self.flight_check()
            if not ok:
                return False, why
        if name == "descend":
            target = self.p.floor_h if approach_h is None else float(approach_h)
            if not APPROACH_MIN_M <= target <= APPROACH_MAX_M:
                return False, f"approach height must be {APPROACH_MIN_M:.2f}-{APPROACH_MAX_M:.2f} m"
            self.approach_h = target
        if name == "pos":
            target = self.pos_h if approach_h is None else float(approach_h)
            if not POS_H_MIN_M <= target <= POS_H_MAX_M:
                return False, f"hold height must be {POS_H_MIN_M:.2f}-{POS_H_MAX_M:.2f} m"
            self.pos_h = target
            self.pos_down = None            # a height typed by hand stops the soft descent
            if self.stage == "pos":         # only the height changes: keep target and filter
                return True, f"pos: height {target * 100:.0f} cm"
            self._pos = None
            self.pad_locator.reset()
        self._cancel_auto()
        return self.arm(stage)

    def pos_descend(self, floor=None):
        """Soft descent inside POSITION HOLD: the height above the pad drops pos_down_rate down
        to floor and stays there. Never changes the flight mode: the pilot sends land."""
        if self.stage != "pos":
            return False, "POSHOLD is not running"
        floor = self.p.pos_down_floor if floor is None else float(floor)
        if not POS_DOWN_MIN_M <= floor <= self.pos_h:
            return False, f"floor must be {POS_DOWN_MIN_M * 100:.0f}-{self.pos_h * 100:.0f} cm"
        self.pos_down, self._pos_down_note = floor, None
        return True, f"down {self.p.pos_down_rate * 100:.0f} cm/s to {floor * 100:.0f} cm"

    def disarm(self, reason="pilot"):
        with self._lock:
            was = self.stage
            self.stage = None
            self.mission, self.auto_step, self._auto_since = False, None, None
            self.last.update(sent=False, v_fwd=0.0, v_right=0.0, v_down=0.0, reason=f"disarmed: {reason}")
        if was and reason == "pilot" and self._guided_now()[0]:
            self.mav.send_velocity_body(0.0, 0.0, 0.0)  # do not coast on the last setpoint
        if was:
            self._log(f"sender disarmed ({reason}); nothing is sent", "WARN")

    def status(self):
        with self._lock:
            d = dict(self.last)
            d.update(stage=self.stage, in_guided=self.in_guided, sent_count=self.sent_count,
                     auto_step=self.auto_step)
        return d

    def mode_word(self):
        """For the law output / logger: SHADOW, ARMED-<stage> (waiting) or ACTIVE-<stage>."""
        with self._lock:
            if not self.stage:
                return "SHADOW"
            return f"{'ACTIVE' if self.in_guided else 'ARMED'}-{self.stage}"

    # ------------------------------------------------------------- loop
    def _loop(self):
        period = 1.0 / max(1.0, self.p.rate_hz)
        while self._running:
            t0 = time.monotonic()
            try:
                self.tick()
            except Exception as e:  # noqa: BLE001 - never let the sender thread die silently
                self.disarm(f"error {e}")
            time.sleep(max(0.0, period - (time.monotonic() - t0)))

    def _guided_now(self):
        st = getattr(self.mav, "state", None)
        if st is None or not hasattr(st, "get_packet_with_time"):
            return False, "no MAVLink state"
        hb, hb_t = st.get_packet_with_time("HEARTBEAT")
        if not hb or hb_t is None:
            return False, "no heartbeat"
        if time.time() - hb_t > self.p.hb_max_age_s:
            return False, "heartbeat lost"
        if not (int(hb.get("base_mode", 0)) & 128):
            return False, "Pixhawk disarmed"
        if int(hb.get("custom_mode", -1)) != GUIDED:
            return False, "not GUIDED"
        return True, ""

    def tick(self, now=None):
        now = time.monotonic() if now is None else now
        guided, why = self._guided_now()
        with self._lock:
            stage, was = self.stage, self.in_guided
            self.in_guided = guided
        if stage and was and not guided:
            self.disarm(f"left GUIDED ({why})")
            return None
        if stage and guided and not was:
            self._log(f"GUIDED detected: sending law output ({stage})", "WARN")
            if self.on_activate:
                self.on_activate()
        if not stage or not guided:
            with self._lock:
                self.last.update(sent=False, reason="disarmed" if not stage else f"waiting: {why}")
            return None

        if stage == "pos":
            return self._pos_tick(now)
        self._pos = None

        ls = self.vision_state.get_landing_shadow() if self.vision_state else {}
        t = ls.get("t")
        if self.mission and t is not None and now - t <= self.p.law_max_age_s:
            self._auto_tick(ls, now)
            stage = self.stage
        reason = "law"
        if stage == "stop":
            vf = vr = vd = 0.0
            reason = "stop: holding"
        elif t is None or now - t > self.p.law_max_age_s:
            vf = vr = vd = 0.0
            reason = "law stale: brake"
        else:
            vf, vr, vd = (float(ls.get(k) or 0.0) for k in ("v_fwd", "v_right", "v_down"))
            n = math.hypot(vf, vr)
            if n > self.p.v_xy_max:
                vf, vr = vf * self.p.v_xy_max / n, vr * self.p.v_xy_max / n
            vd = max(-self.p.v_up_max, min(self.p.v_down_max, vd))
            if stage == "align":
                vd = self._hold(stage, ls.get("h_m"))
            elif stage == "descend":
                h = ls.get("h_m")
                if h is None:
                    vd = min(vd, 0.0)
                elif h < self.approach_h + self.p.hold_deadband and vd >= 0:
                    vd = self._hold(stage, h, self.approach_h)
                    reason = "approach height: holding"
                elif vd > 0:
                    # brake before the floor (same gain as the hold) instead of arriving at
                    # full descend speed: the last flight undershot 0.60 m down to 0.49 m
                    cap = self.p.hold_kp * (h - self.approach_h)
                    if cap < vd:
                        vd = max(0.0, cap)
                        reason = "approach height: slowing"
        if stage == "land" and reason == "law" and vd == 0.0 and ls.get("phase") in ("ALIGN", "DESCEND", "FINAL"):
            # ALIGN/DESCEND/FINAL waiting (error or settling): hold the lidar height (v_down = 0 alone
            # sinks; 2026-11-25 22:50 on BARO it sank 1.29 -> 0.29 m in ALIGN in 8 s, the EKF saw 0.2 m)
            if ls.get("err_m") is None:
                # no marker: hold where it is now, never pull back down to an old height
                # (2026-11-25 20:09:11 descended 0.15 m/s blind after the reacquire climb)
                self._hold_stage, self._hold_h = "land_wait", ls.get("h_m")
            vd = self._hold("land_wait", ls.get("h_m"))
            if ls.get("err_m") is None:
                vd = min(vd, 0.0)
            reason = "waiting for error: holding"
        elif stage == "land" and self._hold_stage == "land_wait":
            self._hold_stage = None
        if stage == "stop" and t is not None and now - t <= self.p.law_max_age_s:
            vd = self._hold(stage, ls.get("h_m"))
        if stage not in ("stop", "align", "land"):
            self._hold_stage = None
        self.mav.send_velocity_body(vf, vr, vd)
        self._check_touchdown(stage, ls, reason == "law", now)
        with self._lock:
            self.sent_count += 1
            self.last = {"sent": True, "v_fwd": round(vf, 4), "v_right": round(vr, 4),
                         "v_down": round(vd, 4), "reason": reason, "t": now}
        return vf, vr, vd

    def _pos_tick(self, now):
        """POSITION HOLD: one LOCAL_NED position target to the Pixhawk (see the module doc)."""
        p, st = self.p, self.mav.state
        lpn, lpn_t = st.get_packet_with_time("LOCAL_POSITION_NED")
        att, att_t = st.get_packet_with_time("ATTITUDE")
        wall = time.time()
        if (not lpn or not att or lpn_t is None or att_t is None
                or wall - lpn_t > p.pos_lpn_max_age_s or wall - att_t > p.pos_lpn_max_age_s):
            self.mav.send_velocity_body(0.0, 0.0, 0.0)
            with self._lock:
                self.last.update(sent=True, v_fwd=0.0, v_right=0.0, v_down=0.0,
                                 reason="pos: no EKF position/attitude: brake", t=now)
            return None
        n, e, d = float(lpn["x"]), float(lpn["y"]), float(lpn["z"])
        vn, ve = float(lpn.get("vx", 0.0)), float(lpn.get("vy", 0.0))
        yaw = float(att["yaw"])
        if self._pos is None:               # stage start: hold here, heading as it is
            self._pos = {"n": n, "e": e, "d": d, "yaw": yaw, "stamp": None, "t_d": now, "zi": 0.0,
                         "lpn": (d, float(lpn.get("vz", 0.0)), lpn_t)}
            self._log(f"POSITION HOLD: target here, height {self.pos_h * 100:.0f} cm above the pad", "WARN")
        ps = self._pos
        # EKF height reset (heightsrc lidar/baro in flight): the EKF z jumps by the difference
        # between the sources (e.g. the table height). Move the target by the same jump, or the
        # Pixhawk would fly to the old height in the new frame.
        pd, pvz, pt_ = ps.get("lpn", (d, 0.0, lpn_t))
        if lpn_t != pt_:
            jump = d - (pd + pvz * max(0.0, min(0.5, lpn_t - pt_)))
            if abs(jump) > p.pos_z_reset_m:
                ps["d"] += jump
                ps["palt"] = None           # the platform-speed estimate would see the jump
                self._log(f"POSITION HOLD: EKF height reset {jump * 100:+.0f} cm, target moved with it", "WARN")
            ps["lpn"] = (d, float(lpn.get("vz", 0.0)), lpn_t)

        # xy: the pad, from each new camera frame
        pt = self.vision_state.get_pixel_target() if self.vision_state else {}
        stamp = pt.get("stamp")
        if (pt.get("detected") and pt.get("follow") and pt.get("pad_fwd_m") is not None
                and stamp is not None and stamp != ps["stamp"]):
            ps["stamp"], ps["seen_t"] = stamp, now
            frame_mono = stamp + float(pt.get("age_s") or 0.0) - float(pt.get("frame_age_s") or 0.0)
            frame_wall = wall - (time.monotonic() - frame_mono)
            self.pad_locator.update(float(pt["pad_fwd_m"]), float(pt["pad_right_m"]), yaw,
                                    (n, e), (vn, ve), lpn_t - frame_wall, now)
        pad_ok = self.pad_locator.fresh(now, p.pos_pad_max_age_s)
        if pad_ok:
            tn, te = self.pad_locator.est
            dn, de = tn - n, te - e
            dist = math.hypot(dn, de)
            if dist > p.pos_max_offset_m:   # never a far jump: walk there
                tn, te = n + dn * p.pos_max_offset_m / dist, e + de * p.pos_max_offset_m / dist
            # once on the pad, the target walks to a new pad estimate at most pos_xy_rate: a pad
            # re-acquired after a loss jumped the target up to 17 cm (2026-12-02 19:42) and kicked
            # the HOLD swing again. The first pad fix after the stage start is taken at once.
            if ps.get("xy_pad") and p.pos_xy_rate > 0:
                step = p.pos_xy_rate * max(0.0, min(0.5, now - ps.get("t_xy", now)))
                mn, me = tn - ps["n"], te - ps["e"]
                md = math.hypot(mn, me)
                if md > step:
                    tn, te = ps["n"] + mn * step / md, ps["e"] + me * step / md
            ps["n"], ps["e"], ps["xy_pad"] = tn, te, True
        ps["t_xy"] = now

        # z: keep the measured height above the pad at pos_h (follows a moving platform)
        ls = self.vision_state.get_landing_shadow() if self.vision_state else {}
        h, h_t = ls.get("h_m"), ls.get("t")
        dt = max(0.0, min(0.5, now - ps["t_d"]))
        ps["t_d"] = now
        lost = ps.get("seen_t") is not None and now - ps["seen_t"] > p.pos_lost_s
        if lost:                             # pad lost: hold xy, climb a little, ignore the lidar
            if ps.get("lost_d") is None:
                ps["lost_d"] = ps["d"]
                self._log(f"POSITION HOLD: pad lost, climbing up to {p.pos_lost_climb_max * 100:.0f} cm "
                          f"to see it again (soft descent paused)", "WARN")
            ps["d"] = max(ps["lost_d"] - p.pos_lost_climb_max, ps["d"] - p.pos_lost_climb * dt)
            ps["palt"], ps["vp"] = None, 0.0
        elif ps.get("lost_d") is not None:
            ps["lost_d"] = None
            self._log("POSITION HOLD: pad seen again", "OK")
        # no marker in this frame: hold the height. The lidar alone may see the floor past the
        # table (18:14: HOLD started without the pad in view, the lidar read the floor and the
        # target went down 15-20 cm/s, 60 cm in 3.5 s until the pilot switched to LOITER)
        unseen = not (pt.get("detected") and pt.get("follow"))
        if lost or unseen:
            if (h is not None and h_t is not None and now - h_t <= p.law_max_age_s
                    and float(h) < p.pos_min_h):
                up = min(p.pos_min_h - float(h), p.pos_vz_max * dt)
                ps["d"] = min(ps["d"], d) - up          # from where it is now, only upward
                if ps.get("lost_d") is not None:
                    ps["lost_d"] = min(ps["lost_d"], ps["d"] + p.pos_lost_climb_max)
                if not ps.get("low_warned"):
                    ps["low_warned"] = True
                    self._log(f"POSITION HOLD: no pad and lidar {float(h) * 100:.0f} cm < "
                              f"{p.pos_min_h * 100:.0f} cm: climbing on the lidar", "WARN")
            else:
                ps["low_warned"] = False
        elif h is not None and h_t is not None and now - h_t <= self.p.law_max_age_s:
            if self.pos_down is not None:    # soft descent: lower the height above the pad
                exy = ls.get("err_m")
                if self.pos_h <= self.pos_down + 1e-6:
                    note = f"at {self.pos_down * 100:.0f} cm: holding, send land when ready"
                elif exy is None or float(exy) > p.pos_down_err:
                    note = f"pad error {'--' if exy is None else f'{float(exy) * 100:.0f}'} cm: holding height"
                else:
                    # already below the ramp (20:12: h 40-50 cm while pos_h sat at 55-60): take the
                    # measured height, so the descent never pulls the drone back up first
                    self.pos_h = max(self.pos_down, min(self.pos_h - p.pos_down_rate * dt, float(h)))
                    note = "descending"
                if note != getattr(self, "_pos_down_note", None):
                    self._pos_down_note = note
                    if note != "descending":
                        self._log(f"SOFT DESCENT: {note}", "OK" if note.startswith("at ") else "WARN")
            err = float(h) - self.pos_h      # + = too high -> target further down
            descending = self.pos_down is not None and self.pos_h > self.pos_down + 1e-6
            band = p.pos_z_i_band_low if err < 0 else p.pos_z_i_band
            if abs(err) < band and not descending:
                ps["zi"] = max(-p.pos_z_i_max, min(p.pos_z_i_max, ps["zi"] + p.pos_z_ki * err * dt))
            # platform vertical speed (up +): its EKF altitude is -d - h, per new camera height
            if h_t != ps.get("h_t"):
                alt, prev = -d - float(h), ps.get("palt")
                if prev is not None and 0.0 < h_t - prev[1] <= 0.5:
                    raw = (alt - prev[0]) / (h_t - prev[1])
                    if abs(raw) > p.pos_ff_step:  # a jump (marker swap, EKF settling), not a table
                        raw = ps.get("vp", 0.0)
                    a = (h_t - prev[1]) / (p.pos_ff_tau_s + (h_t - prev[1]))
                    ps["vp"] = ps.get("vp", 0.0) + a * (raw - ps.get("vp", 0.0))
                elif prev is None or h_t - prev[1] > 0.5:
                    ps["vp"] = 0.0
                ps["palt"], ps["h_t"] = (alt, h_t), h_t
            vp = ps.get("vp", 0.0)
            ff = 0.0 if abs(vp) < p.pos_ff_dead else max(-p.pos_ff_max, min(p.pos_ff_max, p.pos_ff_gain * vp))
            ps["d"] -= ff * dt                # platform rising -> target up with it
            want = d + (err if abs(err) > p.pos_z_deadband else 0.0) + ps["zi"]
            gain = p.pos_vz_gain_low if err < 0 else p.pos_vz_gain
            vz = min(p.pos_vz_max, max(p.pos_vz_min, gain * abs(err)))
            step = vz * dt
            ps["d"] += max(-step, min(step, want - ps["d"]))
        else:
            ps["palt"], ps["vp"] = None, 0.0  # no height: no feed-forward on old data
        self.mav.send_position_local(ps["n"], ps["e"], ps["d"], ps["yaw"])
        with self._lock:
            self.sent_count += 1
            self.last = {"sent": True, "v_fwd": 0.0, "v_right": 0.0, "v_down": 0.0,
                         "reason": (f"pos: target n={ps['n']:+.2f} e={ps['e']:+.2f} d={ps['d']:+.2f}"
                                    f" ({'pad' if pad_ok and not lost else 'PAD LOST: climbing' if lost else 'no pad: last target'})"
                                    f" h={'--' if h is None else f'{float(h):.2f}'}/{self.pos_h:.2f}"
                                    f" plat {ps.get('vp', 0.0) * 100:+.0f} cm/s"
                                    + ("" if self.pos_down is None else
                                       f" | soft descent to {self.pos_down * 100:.0f} cm:"
                                       f" {getattr(self, '_pos_down_note', None) or 'starting'}")),
                         "t": now, "target_ned": (ps["n"], ps["e"], ps["d"]), "pad_ok": pad_ok}
        return ps["n"], ps["e"], ps["d"]

    def _auto_tick(self, ls, now):
        """START MISSION sequence: advance to the next step when this one is done."""
        p, step = self.p, self.auto_step
        h, err, phase = ls.get("h_m"), ls.get("err_m"), ls.get("phase")

        def go(name, stage, msg, approach_h=None):
            with self._lock:
                self.auto_step, self._auto_since = name, None
            if approach_h is not None:
                self.approach_h = approach_h
            self._log(f"MISSION: {msg}", "OK")
            self.arm(stage)

        def arrived_for(target, hold_s):
            """True once the lidar height has been at target (or below it) for hold_s."""
            if h is None or h > target + p.auto_arrive_m:
                self._auto_since = None
                return False
            if self._auto_since is None:
                self._auto_since = now
                self._log(f"MISSION: at {target * 100:.0f} cm, staying {hold_s:.0f} s", "OK")
            return now - self._auto_since >= hold_s

        if step == "align":
            if phase in ("DESCEND", "FINAL"):            # law aligned
                if h is not None and h < p.auto_h1 - p.auto_arrive_m:
                    go("approach2", "descend", f"2/4 already below {p.auto_h1 * 100:.0f} cm: "
                       f"APPROACH {p.auto_h2 * 100:.0f} cm", p.auto_h2)
                else:
                    go("approach1", "descend", f"2/4 APPROACH {p.auto_h1 * 100:.0f} cm", p.auto_h1)
        elif step == "approach1":
            if arrived_for(p.auto_h1, p.auto_hold1_s):
                go("approach2", "descend", f"3/4 APPROACH {p.auto_h2 * 100:.0f} cm", p.auto_h2)
        elif step == "approach2":
            if arrived_for(p.auto_h2, p.auto_hold2_s):
                go("centring", "descend", f"waiting for xy error <= {p.auto_td_err * 100:.1f} cm")
        elif step == "centring":
            if err is None or err > p.auto_td_err:
                self._auto_since = None
            elif self._auto_since is None:
                self._auto_since = now
            elif now - self._auto_since >= p.auto_td_hold_s:
                go("touchdown", "land", f"4/4 TOUCHDOWN (error {err * 100:.1f} cm)")

    def _hold(self, stage, h, target=None):
        """v_down that keeps the lidar height at target (stop/align: the height when the stage
        started). The Pixhawk alone, with v_down = 0, let the drone sink near the ground."""
        if h is None:
            return 0.0
        if target is None:
            if self._hold_stage != stage or self._hold_h is None:
                self._hold_stage, self._hold_h = stage, float(h)
            target = self._hold_h
        err = float(h) - target
        if abs(err) < self.p.hold_deadband:
            return 0.0
        kp, vmax = ((self.p.land_hold_kp, self.p.land_hold_v_max) if stage == "land_wait"
                    else (self.p.hold_kp, self.p.hold_v_max))
        return max(-vmax, min(vmax, kp * err))

    def _check_touchdown(self, stage, ls, fresh, now):
        """Motors off (normal, not forced disarm) only when really stopped on the ground."""
        h = ls.get("h_m")
        if not (fresh and stage == "land" and ls.get("phase") == "TOUCHDOWN"
                and h is not None and h < self.p.disarm_h):
            self._td_since = None
            return
        if self._td_since is None or max(self._td_max, h) - min(self._td_min, h) > self.p.disarm_band_m:
            self._td_since, self._td_min, self._td_max = now, h, h
            return
        self._td_min, self._td_max = min(self._td_min, h), max(self._td_max, h)
        if now - self._td_since < self.p.disarm_after_s:
            return
        if self._last_disarm_tx is None or now - self._last_disarm_tx >= 1.0:
            self._last_disarm_tx = now
            self._log(f"touchdown confirmed at h={h:.2f} m: disarming motors", "WARN")
            self.mav.disarm()
