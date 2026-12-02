# file: ground_station/utils/flight_plots.py
"""MATLAB-style figure of a precision-landing / POSITION HOLD log (the _plnd.csv), made on the
GROUND STATION only (nothing runs on the Pi). PrecLandLogger calls plot_async() when a log that
contains GUIDED closes: the figure is saved as <csv>.png next to the csv and opened.

By hand, also for older flights:
    python -m ground_station.utils.flight_plots experiments/flights/<date>/<flight>/..._plnd.csv [--no-show]
Needs matplotlib on the ground-station PC (pip install matplotlib)."""
import csv
import math
import os
import subprocess
import sys
import threading
from typing import Dict, List, Optional

# MATLAB default color order
C = ["#0072BD", "#D95319", "#EDB120", "#7E2F8E", "#77AC30", "#4DBEEE", "#A2142F"]
MODE_COLORS = {"LOITER": "#DDEEFF", "GUIDED": "#E6F5E0", "GUIDED pos": "#E6F5E0", "LAND": "#FDEBD8"}
NUM = ("t", "det", "h", "e_fwd", "e_right", "err", "fc_fwd", "fc_right", "fc_down", "fc_h",
       "flow_q", "roll", "pitch", "pos_h", "pos_down", "plat_v", "age_ms", "fc_n", "fc_e", "tgt_n", "tgt_e")


def load(path: str) -> Dict[str, list]:
    cols: Dict[str, list] = {}
    with open(path, newline="", encoding="utf-8") as f:
        for row in csv.DictReader(f):
            for k, v in row.items():
                if k in NUM:
                    try:
                        v = float(v)
                    except (TypeError, ValueError):
                        v = math.nan
                cols.setdefault(k, []).append(v)
    return cols


def _spans(t, labels):
    """[(label, t0, t1)] runs of equal labels."""
    out = []
    for ti, lab in zip(t, labels):
        if out and out[-1][0] == lab:
            out[-1][2] = ti
        else:
            if out:
                out[-1][2] = ti
            out.append([lab, ti, ti])
    return out


def _nanstats(v):
    v = [x for x in v if not math.isnan(x)]
    if not v:
        return None
    return {"mean": sum(v) / len(v), "rms": math.sqrt(sum(x * x for x in v) / len(v)), "max": max(v)}


def metrics(d: Dict[str, list]) -> List[str]:
    t, n = d["t"], len(d["t"])
    out = [f"duration {t[-1]:.1f} s, {n} rows"]
    for name in ("GUIDED pos", "LAND", "LOITER"):
        idx = [i for i in range(n) if " ".join(x for x in (d["mode"][i], d["stage"][i]) if x) == name]
        if not idx:
            continue
        seen = [i for i in idx if d["det"][i] == 1]
        lost = sum(1 for a, b in zip(idx, idx[1:]) if d["det"][a] == 1 and d["det"][b] != 1)
        out.append(f"{name}: {t[idx[-1]] - t[idx[0]]:.1f} s, marker {100 * len(seen) / len(idx):.0f}% "
                   f"seen, lost {lost}x")
        e = _nanstats([d["err"][i] for i in idx])
        if e:
            out.append(f"   xy error  mean {100 * e['mean']:.1f}  rms {100 * e['rms']:.1f}  "
                       f"max {100 * e['max']:.1f} cm")
        if name == "GUIDED pos":
            ez = _nanstats([abs(d["h"][i] - d["pos_h"][i]) for i in idx])
            if ez:
                out.append(f"   height-ref |h - pos_h|  mean {100 * ez['mean']:.1f}  "
                           f"max {100 * ez['max']:.1f} cm")
            tn, te = track_error(d)
            tr = _nanstats([math.hypot(tn[i], te[i]) for i in idx])
            if tr and e:
                out.append(f"   EKF vs objetivo  rms {tr['rms']:.1f}  max {tr['max']:.1f} cm  "
                           f"(camara rms {100 * e['rms']:.1f} cm)")
                if tr["rms"] > 0.6 * 100 * e["rms"]:
                    out.append("   -> el Pixhawk no sigue el objetivo: tunear PSC_NE (lazo xy)")
                else:
                    out.append("   -> el EKF cree estar en el objetivo pero la camara ve meneo:")
                    out.append("      deriva del flujo optico / EKF, no de las ganancias")
            hs = [d["h"][i] for i in idx if not math.isnan(d["h"][i])]
            if hs:
                out.append(f"   height {min(hs):.2f}-{max(hs):.2f} m, ref "
                           f"{d['pos_h'][idx[0]]:.2f} -> {d['pos_h'][idx[-1]]:.2f} m")
        sp = _nanstats([math.hypot(d["fc_fwd"][i], d["fc_right"][i]) for i in idx])
        if sp:
            out.append(f"   side speed mean {100 * sp['mean']:.1f}  max {100 * sp['max']:.1f} cm/s")
    return out


def _col(d, k):
    return d.get(k) or [math.nan] * len(d["t"])


def track_error(d):
    """EKF position minus the Pi target (cm, north / east); NaN where either is missing."""
    fn, fe, tn, te = (_col(d, k) for k in ("fc_n", "fc_e", "tgt_n", "tgt_e"))
    return ([100 * (a - b) for a, b in zip(fn, tn)], [100 * (a - b) for a, b in zip(fe, te)])


def make_figure(path: str, out_png: Optional[str] = None) -> str:
    from matplotlib.figure import Figure
    from matplotlib.backends.backend_agg import FigureCanvasAgg

    d = load(path)
    if not d.get("t"):
        raise ValueError("empty log")
    t = d["t"]
    modes = [" ".join(x for x in (m, s) if x) for m, s in zip(d["mode"], d["stage"])]
    fig = Figure(figsize=(15, 13.5), dpi=100, facecolor="white")
    FigureCanvasAgg(fig)
    fig.suptitle(os.path.basename(path), fontsize=12, fontweight="bold")
    axs = fig.subplots(5, 2)

    def shade(ax, lost=True):
        for lab, a, b in _spans(t, modes):
            ax.axvspan(a, b, color=MODE_COLORS.get(lab, "#F2F2F2"), zorder=0, lw=0)
        if lost:
            for lab, a, b in _spans(t, [v == 1 for v in d["det"]]):
                if not lab:
                    ax.axvspan(a, b, color="#BBBBBB", alpha=0.5, zorder=0.5, lw=0)
        ax.grid(True, color="#CCCCCC", lw=0.6)
        ax.set_xlim(t[0], t[-1])
        ax.tick_params(labelsize=8)

    # 1 height: response vs reference
    ax = axs[0][0]
    shade(ax)
    ax.plot(t, d["h"], color=C[0], lw=1.4, label="h medida (lidar/cam)")
    ax.plot(t, d["pos_h"], color=C[1], lw=1.4, ls="--", drawstyle="steps-post", label="referencia pos_h")
    ax.plot(t, d["pos_down"], color=C[4], lw=1.0, ls=":", label="piso soft land")
    ax.plot(t, d["fc_h"], color=C[3], lw=0.8, alpha=0.7, label="EKF altura")
    ax.set_ylabel("altura [m]")
    ax.set_title("Altura sobre el pad (respuesta vs referencia)", fontsize=10)
    ax.legend(fontsize=7, loc="upper right")

    # 2 xy error vs time
    ax = axs[0][1]
    shade(ax)
    ax.plot(t, [100 * v for v in d["e_fwd"]], color=C[0], lw=1.2, label="e_fwd")
    ax.plot(t, [100 * v for v in d["e_right"]], color=C[1], lw=1.2, label="e_right")
    ax.axhline(0, color="k", lw=0.8)
    for y in (-8, 8):
        ax.axhline(y, color=C[6], lw=0.8, ls="--")
    ax.set_ylabel("error [cm]")
    ax.set_title("Error xy al pad (gris = marcador perdido, -- = 8 cm)", fontsize=10)
    ax.legend(fontsize=7, loc="upper right")

    # 3 |err|
    ax = axs[1][0]
    shade(ax)
    ax.plot(t, [100 * v for v in d["err"]], color=C[0], lw=1.2, label="|error|")
    ax.axhline(8, color=C[6], lw=0.8, ls="--", label="umbral soft land 8 cm")
    ax.set_ylabel("|error| [cm]")
    ax.set_title("Magnitud del error xy", fontsize=10)
    ax.legend(fontsize=7, loc="upper right")

    # 4 xy plane
    ax = axs[1][1]
    ef = [100 * v for v in d["e_fwd"]]
    er = [100 * v for v in d["e_right"]]
    pts = [(x, y, ti) for x, y, ti, m in zip(er, ef, t, modes) if not (math.isnan(x) or math.isnan(y))
           and m.startswith("GUIDED")]
    if pts:
        sc = ax.scatter([p[0] for p in pts], [p[1] for p in pts], c=[p[2] for p in pts],
                        cmap="viridis", s=6)
        cb = fig.colorbar(sc, ax=ax)
        cb.set_label("t [s]", fontsize=8)
    for r, col in ((5, C[4]), (8, C[6]), (15, "#999999")):
        th = [i * 2 * math.pi / 100 for i in range(101)]
        ax.plot([r * math.cos(a) for a in th], [r * math.sin(a) for a in th], color=col, lw=0.8, ls="--")
    ax.axhline(0, color="k", lw=0.5)
    ax.axvline(0, color="k", lw=0.5)
    ax.set_aspect("equal", adjustable="datalim")
    ax.set_xlabel("e_right [cm]")
    ax.set_ylabel("e_fwd [cm]")
    ax.set_title("Plano xy en GUIDED (circulos 5 / 8 / 15 cm)", fontsize=10)
    ax.grid(True, color="#CCCCCC", lw=0.6)
    ax.tick_params(labelsize=8)

    # 5 velocity
    ax = axs[2][0]
    shade(ax, lost=False)
    ax.plot(t, [100 * v for v in d["fc_fwd"]], color=C[0], lw=1.0, label="v_fwd")
    ax.plot(t, [100 * v for v in d["fc_right"]], color=C[1], lw=1.0, label="v_right")
    ax.plot(t, [100 * v for v in d["fc_down"]], color=C[2], lw=0.8, label="v_down")
    ax.axhline(0, color="k", lw=0.6)
    ax.set_ylabel("velocidad [cm/s]")
    ax.set_title("Velocidad del Pixhawk (cuerpo)", fontsize=10)
    ax.legend(fontsize=7, loc="upper right")

    # 6 attitude
    ax = axs[2][1]
    shade(ax, lost=False)
    ax.plot(t, d["roll"], color=C[0], lw=1.0, label="roll")
    ax.plot(t, d["pitch"], color=C[1], lw=1.0, label="pitch")
    ax.axhline(0, color="k", lw=0.6)
    ax.set_ylabel("angulo [deg]")
    ax.set_title("Actitud", fontsize=10)
    ax.legend(fontsize=7, loc="upper right")

    # 7 platform speed estimate + flow quality
    ax = axs[3][0]
    shade(ax, lost=False)
    ax.plot(t, [100 * v for v in d["plat_v"]], color=C[4], lw=1.2, label="plataforma estimada")
    ax.axhline(0, color="k", lw=0.6)
    ax.set_ylabel("v plataforma [cm/s]")
    ax.set_xlabel("t [s]")
    ax2 = ax.twinx()
    ax2.plot(t, d["flow_q"], color=C[5], lw=0.6, alpha=0.6, label="calidad flujo")
    ax2.set_ylim(0, 260)
    ax2.set_ylabel("calidad flujo", fontsize=8)
    ax2.tick_params(labelsize=8)
    ax.set_title("Velocidad estimada de la mesa / calidad del flujo optico", fontsize=10)
    ax.legend(fontsize=7, loc="upper left")

    # 8 EKF position vs the Pi target (does the Pixhawk follow what the Pi asks?)
    ax = axs[3][1]
    shade(ax)
    tn, te = track_error(d)
    ax.plot(t, tn, color=C[0], lw=1.1, label="EKF - objetivo norte")
    ax.plot(t, te, color=C[1], lw=1.1, label="EKF - objetivo este")
    ax.plot(t, [100 * v for v in d["err"]], color="#888888", lw=0.8, ls="--", label="|error| camara")
    ax.axhline(0, color="k", lw=0.6)
    ax.set_ylabel("[cm]")
    ax.set_xlabel("t [s]")
    if all(math.isnan(v) for v in tn):
        ax.text(0.5, 0.5, "log sin fc_n/tgt_n (vuelo anterior al cambio)", ha="center",
                transform=ax.transAxes, fontsize=9, color="#888888")
    ax.set_title("Seguimiento del Pixhawk: posicion EKF vs objetivo del Pi", fontsize=10)
    ax.legend(fontsize=7, loc="upper right")

    # 9 metrics
    axs[4][1].axis("off")
    ax = axs[4][0]
    ax.axis("off")
    txt = "\n".join(metrics(d))
    legend = "fondo: azul LOITER, verde GUIDED, naranja LAND, gris marcador perdido"
    ax.text(0.0, 1.0, txt + "\n\n" + legend, va="top", ha="left", family="monospace", fontsize=9,
            transform=ax.transAxes)

    fig.tight_layout(rect=(0, 0, 1, 0.97))
    out_png = out_png or path[:-4] + ".png"
    fig.savefig(out_png)
    return out_png


def show(png: str):
    try:
        if sys.platform.startswith("win"):
            os.startfile(png)                       # type: ignore[attr-defined]
        elif sys.platform == "darwin":
            subprocess.Popen(["open", png])
        else:
            subprocess.Popen(["xdg-open", png], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    except Exception as e:
        print(f"[FLIGHT_PLOTS] could not open {png}: {e}")


def plot_async(csv_path: str, open_after: bool = True):
    """Background thread: never blocks the logger."""
    def run():
        try:
            png = make_figure(csv_path)
            print(f"[FLIGHT_PLOTS] Figure -> {png}")
            if open_after:
                show(png)
        except ImportError:
            print("[FLIGHT_PLOTS] matplotlib missing on this PC: pip install matplotlib")
        except Exception as e:
            print(f"[FLIGHT_PLOTS] figure failed: {e}")
    threading.Thread(target=run, daemon=True, name="flight-plots").start()


if __name__ == "__main__":
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    if not args:
        print(__doc__)
        sys.exit(1)
    for p in args:
        png = make_figure(p)
        print(png)
        if "--no-show" not in sys.argv:
            show(png)
