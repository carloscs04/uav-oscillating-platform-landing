# File: ground_station/panel/views/nodes/control_view.py

import math
import time
import tkinter as tk
from collections import deque
from ground_station.utils.colors import (
    BG_CARD, BG_DARK, FG_CYAN, FG_WHITE, ACCENT_GREEN, ACCENT_RED,
    BG_PLOT_CANVAS, COLOR_PLOT_REF, COLOR_PLOT_ACT, COLOR_PLOT_GRID,
    COLOR_PLOT_AXIS, COLOR_PLOT_ZERO, COLOR_PLOT_TEXT
)
from ground_station.receivers.nodes.control_rx import ControlReceiver

NAN = float("nan")
# What each axis shows (ground station only: from the vision packets the Pi already sends)
AXIS_INFO = {"X": ("err fwd", "cm"), "Y": ("err right", "cm"), "Z": ("altura", "m")}
GUIDED, LAND = 4, 9          # ArduCopter custom_mode
TITLE_LIVE = " 3-Axis: X err adelante [cm] | Y err derecha [cm] | Z altura vs pos_h [m] (en vivo 15 s) "


def _flight_mode():
    """(armed, custom_mode) from the ground station MAVLink receiver, or None."""
    try:
        from ground_station.utils.vision_logger import VisionExperimentLogger
        return VisionExperimentLogger._mavlink_mode()
    except Exception:
        return None


class ControlView3Axis(tk.LabelFrame):
    """3-Axis (X, Y, Z) Real-Time Trajectory Plotting with MATLAB Dark Grid styling and Inspector Popups."""

    def __init__(self, parent, max_history: int = 300, control_rx=None, **kwargs):
        super().__init__(
            parent, text=TITLE_LIVE,
            font=("Helvetica", 10, "bold"), fg=FG_CYAN, bg=BG_CARD,
            bd=2, relief="groove", pady=6, padx=6, **kwargs
        )
        self.max_history = max_history
        self.control_rx = control_rx

        self.history = {ax: {"ref": deque([NAN] * max_history, maxlen=max_history),
                             "act": deque([NAN] * max_history, maxlen=max_history)}
                        for ax in ("X", "Y", "Z")}

        # GUIDED recording: the whole GUIDED (+ the LAND after it) is kept, nothing scrolls away;
        # it stays frozen on screen after the flight until the next GUIDED starts a new one
        self.rec = {ax: {"ref": [], "act": []} for ax in ("X", "Y", "Z")}
        self.rec_active = False
        self.rec_t0 = 0.0
        self.rec_t1 = 0.0
        self.mode_source = _flight_mode

        self.canvases = {}
        self.active_popups = {}

        for axis in ["X", "Y", "Z"]:
            frame = tk.Frame(self, bg=BG_CARD)
            frame.pack(fill="x", pady=2)

            lbl = tk.Label(frame, text=AXIS_INFO[axis][0], font=("Consolas", 9, "bold"), fg=FG_WHITE, bg=BG_CARD, width=9)
            lbl.pack(side="left")

            canvas = tk.Canvas(frame, bg=BG_PLOT_CANVAS, height=65, highlightthickness=1, highlightbackground=COLOR_PLOT_AXIS)
            canvas.pack(side="left", fill="both", expand=True, padx=4)
            canvas.bind("<Configure>", lambda event, a=axis: self._render_axis_canvas(self.canvases[a], a))
            self.canvases[axis] = canvas

            btn_expand = tk.Button(
                frame, text="🔍 Expand", bg="#3949ab", fg="white",
                font=("Helvetica", 8, "bold"), bd=0, relief="flat", padx=8, pady=2, cursor="hand2",
                command=lambda a=axis: self.open_expanded_axis_view(a)
            )
            btn_expand.pack(side="right", padx=(2, 0))

        # Loop autónomo de redibujo a 20Hz (50ms)
        self._start_auto_update()

    def _start_auto_update(self):
        """Timer loop de 50ms para actualizar telemetría y redibujar."""
        self.update_view()
        self.after(50, self._start_auto_update)

    def open_expanded_axis_view(self, axis: str):
        """Abre ventana modal popup en alta resolución para inspección de eje único."""
        if axis in self.active_popups:
            popup_info = self.active_popups[axis]
            if popup_info["window"].winfo_exists():
                popup_info["window"].lift()
                popup_info["window"].focus_set()
                return

        win = tk.Toplevel(self.winfo_toplevel())
        win.title(f"Axis {axis} Trajectory Inspector")
        win.geometry("720x450")
        win.configure(bg=BG_DARK)
        win.minsize(500, 320)

        hdr = tk.Frame(win, bg=BG_CARD, pady=8, padx=12)
        hdr.pack(fill="x")

        tk.Label(hdr, text=f"AXIS {axis} HIGH-PRECISION SCOPE", font=("Helvetica", 11, "bold"), fg=FG_CYAN, bg=BG_CARD).pack(side="left")

        stats_lbl = tk.Label(hdr, text="Ref: 0.00 | Act: 0.00 | Err: 0.00", font=("Consolas", 10, "bold"), fg=FG_WHITE, bg=BG_CARD)
        stats_lbl.pack(side="right")

        canvas_frame = tk.Frame(win, bg=BG_DARK, pady=10, padx=10)
        canvas_frame.pack(fill="both", expand=True)

        expanded_canvas = tk.Canvas(canvas_frame, bg=BG_PLOT_CANVAS, highlightthickness=1, highlightbackground=COLOR_PLOT_AXIS)
        expanded_canvas.pack(fill="both", expand=True)

        legend_frame = tk.Frame(win, bg=BG_CARD, pady=4, padx=10)
        legend_frame.pack(fill="x")
        tk.Label(legend_frame, text="─── Reference Setpoint", fg=COLOR_PLOT_REF, bg=BG_CARD, font=("Consolas", 9, "bold")).pack(side="left", padx=10)
        tk.Label(legend_frame, text="─── Actual Telemetry", fg=COLOR_PLOT_ACT, bg=BG_CARD, font=("Consolas", 9, "bold")).pack(side="left", padx=10)

        self.active_popups[axis] = {
            "window": win,
            "canvas": expanded_canvas,
            "stats_lbl": stats_lbl
        }

        def _on_close():
            if axis in self.active_popups:
                del self.active_popups[axis]
            win.destroy()

        win.protocol("WM_DELETE_WINDOW", _on_close)

    def _vision_data(self):
        """X/Y: pad error seen by the camera (ref 0, cm); Z: height above the pad vs the HOLD
        reference pos_h (m). Gaps (NaN) while the marker is not seen. None = no vision data."""
        try:
            from ground_station.receivers.nodes.vision_rx import VisionReceiver
        except Exception:
            return None
        vis = getattr(VisionReceiver, "_active_instance", None)
        if vis is None:
            return None
        pt = vis.get_packet("pixel_target", {}) or {}
        ls = vis.get_packet("landing_shadow", {}) or {}
        if not pt and not ls:
            return None
        if time.time() - float(getattr(vis, "last_seen", 0.0) or 0.0) > 2.0:
            return [NAN, NAN, NAN], [NAN, NAN, NAN]

        def f(v):
            try:
                return float(v)
            except (TypeError, ValueError):
                return NAN
        det = bool(pt.get("detected"))
        ef = 100 * f(pt.get("pad_fwd_m")) if det else NAN
        er = 100 * f(pt.get("pad_right_m")) if det else NAN
        h = f(pt.get("h_m")) if pt.get("h_m") is not None else f(ls.get("h_m"))
        zref = f(ls.get("pos_h")) if ls.get("stage") == "pos" else NAN
        return [0.0, 0.0, zref], [ef, er, h]

    def update_view(self):
        """Vision packets first (pad error and HOLD height); old control packets as fallback."""
        data = self._vision_data()
        if data is not None:
            self.update_position(*data)
            return
        rx = self.control_rx or getattr(ControlReceiver, "_active_instance", None)
        if rx is None:
            return

        if hasattr(rx, "get_control_data"):
            pos_ref, pos_act = rx.get_control_data()
            self.update_position(pos_ref, pos_act)

    def _update_recording(self, now: float):
        """Start a new recording when GUIDED begins, keep it through LAND, freeze it after."""
        try:
            st = self.mode_source()
        except Exception:
            st = None
        mode = st[1] if st and st[0] else None
        if mode == GUIDED and not self.rec_active:
            self.rec = {ax: {"ref": [], "act": []} for ax in ("X", "Y", "Z")}
            self.rec_active, self.rec_t0 = True, now
        elif self.rec_active and mode not in (GUIDED, LAND):
            self.rec_active = False
        if self.rec_active:
            self.rec_t1 = now
        n = len(self.rec["X"]["act"])
        dur = self.rec_t1 - self.rec_t0
        if self.rec_active:
            title = f" 3-Axis: GRABANDO GUIDED {dur:.0f} s | X/Y err [cm]  Z altura vs pos_h [m] "
        elif n:
            title = f" 3-Axis: ultimo GUIDED ({dur:.0f} s, congelado) | X/Y err [cm]  Z altura vs pos_h [m] "
        else:
            title = TITLE_LIVE
        if self.cget("text") != title:
            self.config(text=title)

    def _series(self, axis: str):
        """What is drawn: the GUIDED recording if there is one, else the live 15 s window."""
        if self.rec[axis]["act"]:
            return self.rec[axis]["ref"], self.rec[axis]["act"]
        return list(self.history[axis]["ref"]), list(self.history[axis]["act"])

    def update_position(self, pos_ref: list, pos_act: list):
        """Añade vectores de telemetría y redibuja los canvas inline y popups."""
        if len(pos_ref) >= 3 and len(pos_act) >= 3:
            self._update_recording(time.time())
            for idx, axis in enumerate(["X", "Y", "Z"]):
                ref_val = float(pos_ref[idx])
                act_val = float(pos_act[idx])

                self.history[axis]["ref"].append(ref_val)
                self.history[axis]["act"].append(act_val)
                if self.rec_active:
                    self.rec[axis]["ref"].append(ref_val)
                    self.rec[axis]["act"].append(act_val)

                # Renderizar inline canvas
                self._render_axis_canvas(self.canvases[axis], axis)

                # Renderizar popup abierto
                if axis in self.active_popups:
                    popup = self.active_popups[axis]
                    if popup["window"].winfo_exists():
                        err = act_val - ref_val
                        unit = AXIS_INFO[axis][1]
                        popup["stats_lbl"].config(
                            text=f"Ref: {ref_val:+.2f} | Act: {act_val:+.2f} | Err: {err:+.2f} {unit}"
                        )
                        self._render_axis_canvas(popup["canvas"], axis, is_expanded=True)

    def _render_axis_canvas(self, canvas: tk.Canvas, axis: str, is_expanded: bool = False):
        """Motor de graficado estilo MATLAB con grilla oscura y curvas de trayectoria."""
        canvas.delete("all")

        w = canvas.winfo_width()
        h = canvas.winfo_height()

        if w < 20 or h < 20:
            w = 680 if is_expanded else 300
            h = 300 if is_expanded else 65

        ref_data, act_data = self._series(axis)
        step = max(1, len(act_data) // max(1, int(w)))     # long recordings: ~1 point per pixel
        ref_data, act_data = ref_data[::step], act_data[::step]

        finite = [v for v in ref_data + act_data if not math.isnan(v)]
        pad = 2.0 if AXIS_INFO[axis][1] == "cm" else 0.05
        if axis in ("X", "Y"):          # error axes: symmetric, at least +-15 cm (camera view)
            m = max([15.0] + [abs(v) + pad for v in finite])
            min_val, max_val = -m, m
        else:
            min_val = (min(finite) if finite else 0.0) - pad
            max_val = (max(finite) if finite else 1.0) + pad
            if max_val - min_val < 0.3:
                mid = (max_val + min_val) / 2
                min_val, max_val = mid - 0.15, mid + 0.15

        range_val = max_val - min_val
        dx = w / max(1, len(act_data) - 1)

        # Grilla de fondo
        y_divs = 8 if is_expanded else 4
        x_divs = 12 if is_expanded else 6

        for i in range(1, y_divs):
            gy = (h / y_divs) * i
            canvas.create_line(0, gy, w, gy, fill=COLOR_PLOT_GRID, dash=(2, 4))

        for i in range(1, x_divs):
            gx = (w / x_divs) * i
            canvas.create_line(gx, 0, gx, h, fill=COLOR_PLOT_GRID, dash=(2, 4))

        # Línea de referencia Cero
        if min_val <= 0.0 <= max_val:
            zero_y = h - ((0.0 - min_val) / range_val * h)
            canvas.create_line(0, zero_y, w, zero_y, fill=COLOR_PLOT_ZERO, width=1.5)

        def segments(data):
            """Polylines split at NaN (marker lost / no reference): gaps, not fake lines."""
            seg = []
            for i, val in enumerate(data):
                if math.isnan(val):
                    if len(seg) >= 4:
                        yield seg
                    seg = []
                    continue
                seg.extend([i * dx, h - ((val - min_val) / range_val * h)])
            if len(seg) >= 4:
                yield seg

        # Trayectoria Setpoint (Línea punteada roja)
        for pts in segments(ref_data):
            canvas.create_line(pts, fill=COLOR_PLOT_REF, width=2.0 if is_expanded else 1.5, dash=(4, 3))

        # Telemetría Real (Línea sólida verde)
        for pts in segments(act_data):
            canvas.create_line(pts, fill=COLOR_PLOT_ACT, width=2.5 if is_expanded else 2.0)

        # Etiquetas de escala en ejes
        font_size = 9 if is_expanded else 7
        unit = AXIS_INFO[axis][1]
        canvas.create_text(8, 8, text=f"Max: {max_val:.2f} {unit}", fill=COLOR_PLOT_TEXT, font=("Consolas", font_size, "bold"), anchor="nw")
        canvas.create_text(8, h - 8, text=f"Min: {min_val:.2f} {unit}", fill=COLOR_PLOT_TEXT, font=("Consolas", font_size, "bold"), anchor="sw")