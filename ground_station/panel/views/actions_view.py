# File: ground_station/panel/views/actions_view.py

import time
import tkinter as tk
from tkinter import messagebox
from ground_station.utils.colors import BG_CARD, FG_CYAN
from ground_station.receivers.nodes.master_rx import MasterReceiver
from ground_station.receivers.nodes.vision_rx import VisionReceiver
from ground_station.transmiters.main_command_tx import MainCommandTransmitter


class ActionsView(tk.LabelFrame):
    """Panel flight controls. Mode buttons (GUIDED / LAND / LOITER) only send what the pilot
    presses; nothing here changes the mode on its own, and the RC mode switch still wins.
    HOLD = poshold <cm> (GUIDED: centred over the pad at that height above it, follows the table);
    the arrows change the height (live while HOLD runs). SOFT LAND = poshold down: 3 cm/s
    relative to the pad down to 45 cm, then it holds there until LAND is pressed.
    The old Pi stages (landshadow start/arm ...) are still available in the terminal."""

    COLOR_IDLE = "#0277bd"     # off but usable (gray looked disabled)
    COLOR_WAITING = "#f9a825"
    COLOR_ACTIVE = "#2e7d32"
    COLOR_MODE = "#455a64"
    COLOR_LAND = "#6a1b9a"
    HOLD_MIN_CM, HOLD_MAX_CM, HOLD_STEP_CM = 30, 150, 5
    SOFT_FLOOR_CM = 45         # 30 until 20:43 (Pi hold swings +-10 cm below ~45 cm); LAND+PLND does the rest

    def __init__(self, parent, controller=None, **kwargs):
        super().__init__(
            parent, text=" Flight Controls ", font=("Helvetica", 10, "bold"),
            fg=FG_CYAN, bg=BG_CARD, bd=2, relief="groove", pady=8, **kwargs
        )
        self.controller = controller
        self.cmd_tx = getattr(MainCommandTransmitter, "_active_instance", None) or MainCommandTransmitter()

        self._live_stage: str = ""
        self._live_state: str = ""
        self._hold_cm: int = 60
        self._last_hb_tx: float = 0.0

        btn_grid = tk.Frame(self, bg=BG_CARD)
        btn_grid.pack(anchor="w", padx=10)

        # takefocus=0: a focused Tk button fires on the SPACE key; flight buttons only by mouse click
        b_style = {"font": ("Helvetica", 9, "bold"), "bd": 0, "padx": 10, "pady": 6, "cursor": "hand2",
                   "takefocus": 0}
        a_style = {"font": ("Helvetica", 9, "bold"), "bd": 0, "padx": 6, "pady": 0, "cursor": "hand2",
                   "bg": "#37474f", "fg": "white", "takefocus": 0}
        col = 0

        def put(widget, padx=(0, 5)):
            nonlocal col
            widget.grid(row=0, column=col, padx=padx, sticky="ns")
            col += 1
            return widget

        self.btn_guided = put(tk.Button(btn_grid, text="GUIDED", bg=self.COLOR_MODE, fg="white",
                                        command=lambda: self.cmd_mode("GUIDED"), **b_style))

        hold = tk.Frame(btn_grid, bg=BG_CARD)
        self.btn_hold = tk.Button(hold, text=self._hold_text(), bg=self.COLOR_IDLE, fg="white",
                                  command=self.cmd_hold, **b_style)
        self.btn_hold.pack(side="left", fill="y")
        arrows = tk.Frame(hold, bg=BG_CARD)
        arrows.pack(side="left", fill="y", padx=(2, 0))
        tk.Button(arrows, text="\u25b2", command=lambda: self.cmd_hold_step(+1), **a_style).pack(fill="both", expand=True)
        tk.Button(arrows, text="\u25bc", command=lambda: self.cmd_hold_step(-1), **a_style).pack(fill="both", expand=True)
        put(hold)

        self.btn_soft = put(tk.Button(btn_grid, text=f"SOFT LAND ({self.SOFT_FLOOR_CM} cm)",
                                      bg=self.COLOR_IDLE, fg="white", command=self.cmd_soft_land, **b_style))
        self.btn_land = put(tk.Button(btn_grid, text="LAND", bg=self.COLOR_LAND, fg="white",
                                      command=self.cmd_land, **b_style))
        self.btn_loiter = put(tk.Button(btn_grid, text="LOITER", bg=self.COLOR_MODE, fg="white",
                                        command=lambda: self.cmd_mode("LOITER"), **b_style))

        self.btn_abort = put(tk.Button(btn_grid, text="ABORT", bg="#c62828", fg="white",
                                       command=self.cmd_abort, **b_style), padx=(15, 5))
        self.btn_calibrate = put(tk.Button(btn_grid, text="CALIBRATE", bg="#4527a0", fg="white",
                                           command=self.cmd_calibrate, **b_style))
        self.btn_baro = put(tk.Button(btn_grid, text="BARO FLIGHT", bg="#1565c0", fg="white",
                                      command=self.cmd_baro_flight, **b_style))

        self.lbl_status = tk.Label(self, text="", font=("Helvetica", 9), fg="#b0bec5", bg=BG_CARD, anchor="w")
        self.lbl_status.pack(anchor="w", padx=10, pady=(4, 0))

        self._sync_ui_loop()

    def _hold_text(self):
        return f"HOLD {self._hold_cm} cm"

    def _send_silent_heartbeat(self):
        """Sends a 1 Hz silent ping to RPi MasterNode so the 10s disconnect failsafe knows GCS is alive."""
        now = time.time()
        if now - self._last_hb_tx < 1.0:
            return
        self._last_hb_tx = now

        rx = getattr(MasterReceiver, "_active_instance", None)
        if rx and hasattr(rx, "send_terminal_command"):
            rx.send_terminal_command("gcs_hb")
        else:
            self.cmd_tx.send_command("gcs_hb")

    def _sync_ui_loop(self):
        """Polls live telemetry and lights HOLD / SOFT LAND from what the Pi really runs."""
        self._send_silent_heartbeat()

        rx = getattr(MasterReceiver, "_active_instance", None)
        armed = False
        fsm_state = "OFFLINE"
        online = False

        if rx:
            last_seen = getattr(rx, "last_seen", 0.0)
            if last_seen > 0.0 and (time.time() - last_seen) <= 2.5:
                online = True
                packets = rx.get_all_packets() if hasattr(rx, "get_all_packets") else {}
                m_status = packets.get("master_status", {}) if isinstance(packets, dict) else {}
                if isinstance(m_status, dict) and m_status:
                    armed = bool(m_status.get("armed", False))
                    fsm_state = str(m_status.get("system_state", "READY")).upper()

        if self.controller:
            self.controller.is_armed = armed
            self.controller.in_flight = (fsm_state == "MISSION_ACTIVE")

        vis_rx = getattr(VisionReceiver, "_active_instance", None)
        shadow = (vis_rx.get_packet("landing_shadow", {}) or {}) if (vis_rx and online) else {}
        state, _, stage = str(shadow.get("mode", "SHADOW")).partition("-")
        self._live_state, self._live_stage = state, stage
        pos_on = stage == "pos"
        live_color = self.COLOR_ACTIVE if state == "ACTIVE" else self.COLOR_WAITING
        down = shadow.get("pos_down") if pos_on else None
        self.btn_hold.config(text=self._hold_text(),
                             bg=live_color if (pos_on and down is None) else self.COLOR_IDLE)
        self.btn_soft.config(bg=live_color if down is not None else self.COLOR_IDLE)
        at_bottom = False
        if pos_on:
            ph = shadow.get("pos_h")
            h = shadow.get("h_m") if shadow.get("h_m") is not None else shadow.get("h")
            txt = f"HOLD {'ON' if state == 'ACTIVE' else 'waiting for GUIDED'}: target "
            txt += f"{ph * 100:.0f} cm" if isinstance(ph, (int, float)) else "--"
            if isinstance(h, (int, float)):
                txt += f", now {h * 100:.0f} cm"
            if ph is None:
                txt += "  (Pi without the new fields: restart uav-opl.service)"
            if down is not None:
                at_bottom = isinstance(ph, (int, float)) and ph <= down + 0.005
                note = str(shadow.get("sent_reason") or "").partition("soft descent to ")[2]
                note = note.partition(": ")[2] if note else ""
                txt += f" | SOFT LAND to {down * 100:.0f} cm"
                txt += ": AT THE BOTTOM -> PRESS LAND" if at_bottom else (f": {note}" if note else "")
            self.lbl_status.config(text=txt, fg="#ffeb3b" if at_bottom else "#b0bec5",
                                   font=("Helvetica", 11 if at_bottom else 9, "bold" if at_bottom else "normal"))
        else:
            self.lbl_status.config(text="HOLD off" if online else "Pi offline", fg="#b0bec5",
                                   font=("Helvetica", 9, "normal"))
        # SOFT LAND finished: the LAND button blinks until it is pressed (or the state changes)
        if at_bottom:
            self._blink = not getattr(self, "_blink", False)
            self.btn_land.config(text="\u25b6 LAND NOW", bg=self.COLOR_ACTIVE if self._blink else self.COLOR_LAND)
            if not getattr(self, "_bottom_logged", False) and self.controller and hasattr(self.controller, "_emit_log"):
                self.controller._emit_log("[READY] SOFT LAND at the bottom: press LAND.")
            self._bottom_logged = True
        else:
            self._bottom_logged = False
            self.btn_land.config(text="LAND", bg=self.COLOR_LAND)

        self.after(200, self._sync_ui_loop)

    def _dispatch_to_master(self, cli_command: str, log_msg: str) -> bool:
        rx = getattr(MasterReceiver, "_active_instance", None)
        if rx and hasattr(rx, "send_terminal_command"):
            sent = rx.send_terminal_command(cli_command)
        else:
            sent = self.cmd_tx.send_command(cli_command)

        if self.controller and hasattr(self.controller, "_emit_log"):
            if sent:
                self.controller._emit_log(log_msg)
            else:
                self.controller._emit_log("[ERROR] RPi MasterNode OFFLINE. Command not sent.")
        return sent

    def cmd_mode(self, mode: str):
        """Only when the pilot presses it. The RC mode switch still wins when it is moved."""
        self._dispatch_to_master(f"mode {mode}", f"[TX] mode {mode} (pressed by the pilot).")

    def cmd_hold(self):
        if self._live_stage == "pos":
            # 2026-12-02 21:33 aeris: a click meant for SOFT LAND (next to it) hit HOLD and turned the
            # hold off 8 s in; the drone then sat at zero velocity, not following the pad, and drifted.
            # Turning it off now needs a confirmation; LOITER (RC or button) is the normal way out.
            if not messagebox.askyesno(
                    "HOLD is running",
                    "Turn POSITION HOLD OFF?\n\nThe drone stops following the pad and only holds zero "
                    "velocity in GUIDED.\nTo fly by hand use LOITER instead.\n\n(For SOFT LAND press "
                    "the SOFT LAND button.)",
                    icon="warning", default="no", parent=self.winfo_toplevel()):
                if self.controller and hasattr(self.controller, "_emit_log"):
                    self.controller._emit_log("[HOLD] still running (HOLD OFF cancelled).")
                return
            self._dispatch_to_master("poshold off", "[TX] HOLD OFF (confirmed): zero velocity; leave GUIDED (LOITER) to fly by hand.")
        else:
            self._dispatch_to_master(f"poshold {self._hold_cm}", f"[TX] HOLD {self._hold_cm} cm over the pad (needs GUIDED).")

    def cmd_hold_step(self, sign: int):
        self._hold_cm = max(self.HOLD_MIN_CM, min(self.HOLD_MAX_CM, self._hold_cm + sign * self.HOLD_STEP_CM))
        self.btn_hold.config(text=self._hold_text())
        if self._live_stage == "pos":          # running: change the height now (stops SOFT LAND)
            self._dispatch_to_master(f"poshold {self._hold_cm}", f"[TX] HOLD height -> {self._hold_cm} cm.")

    def cmd_soft_land(self):
        if self._live_stage != "pos":
            if self.controller and hasattr(self.controller, "_emit_log"):
                self.controller._emit_log("[BLOCKED] SOFT LAND needs HOLD running first (GUIDED, then HOLD).")
            return
        self._dispatch_to_master(f"poshold down {self.SOFT_FLOOR_CM}",
                                 f"[TX] SOFT LAND: 3 cm/s over the pad down to {self.SOFT_FLOOR_CM} cm, then press LAND.")

    def cmd_land(self):
        self._dispatch_to_master("land", "[TX] LAND (PLND) pressed by the pilot.")

    def cmd_calibrate(self):
        """Gyro, level and baro in that order, on the Pi (each waits for the Pixhawk ACK)."""
        if self.controller and getattr(self.controller, "is_armed", False):
            self.controller._emit_log("[BLOCKED] Calibrate only while DISARMED.")
            return
        self._dispatch_to_master("calibrate all", "[TX] CALIBRATE: gyro -> level -> baro. Keep the drone still and level.")

    def cmd_baro_flight(self):
        """Height source to baro, then baro calibration (sets this spot as 0 m)."""
        if self.controller and getattr(self.controller, "is_armed", False):
            self.controller._emit_log("[BLOCKED] Baro flight setup only while DISARMED.")
            return
        self._dispatch_to_master("baroflight", "[TX] BARO FLIGHT: heightsrc baro -> calibrate baro.")

    def cmd_abort(self):
        self._dispatch_to_master("abort", "[EMERGENCY] 'abort' sent to MasterNode!")
