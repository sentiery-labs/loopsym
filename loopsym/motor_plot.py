"""Plot the motor study from exported CSV traces only."""

from pathlib import Path

from .motor_study import HOVER


def plot(out):
    import matplotlib.pyplot as plt
    from matplotlib.lines import Line2D
    import numpy as np

    out = Path(out)
    names = ("ideal", "clip", "priority")
    labels = ("Ideal input", "Independent clipping", "Roll / pitch priority")
    colors = ("#23385a", "#c34a25", "#008376")
    series = [np.genfromtxt(out/f"{k}.csv", names=True, delimiter=",") for k in names]
    styles = (dict(ls="--", lw=1.7, zorder=4), dict(lw=2.2), dict(lw=3))
    with plt.rc_context({"font.size": 10, "axes.spines.top": False, "axes.spines.right": False,
                         "axes.edgecolor": "#bbc8d5", "text.color": "#142a43",
                         "axes.labelcolor": "#30465c", "ytick.color": "#30465c", "xtick.color": "#30465c"}):
        fig, axes = plt.subplots(2, 2, figsize=(12, 7.6))
        fig.subplots_adjust(top=.79, left=.08, right=.965, bottom=.13, hspace=.53, wspace=.21)
        fig.text(.08, .938, "APE-DSC with motor limits", weight="bold", fontsize=19)
        fig.text(.08, .891, f"ICAECT 2021 model    /    1 ms RK4    /    0–{2*HOVER:.4f} N per motor"
                 "    /    Strong disturbance from 8 s", fontsize=11)
        fig.legend([Line2D([], [], color=c, **s) for c, s in zip(colors, styles)], labels,
                   loc="center left", bbox_to_anchor=(.56, .95), ncol=3, frameon=False, columnspacing=1.2)
        for ax, title, unit in zip(axes.flat,
                ("Pitch error during the first 0.5 s", "Yaw error during the first 0.5 s",
                 "Largest roll or pitch error", "Motor 1 under independent clipping"),
                ("|Pitch| (deg)", "|Yaw| (deg)", "Max. tilt axis (deg)", "Thrust (N)")):
            ax.set_title(title, loc="left", weight="bold", pad=9, fontsize=12)
            ax.set_ylabel(unit)
            ax.grid(axis="y", color="#d9e2eb", lw=.7)
            ax.set_axisbelow(True)
            ax.set_xlim(8, 8.5)
            ax.set_xlabel("Time (s)")
        a, b, c, d = axes.flat
        for data, color, style in zip(series, colors, styles):
            t = data["time_s"]
            a.plot(t, abs(data["pitch_deg"]), color=color, **style)
            b.plot(t, abs(data["yaw_deg"]), color=color, **style)
            tilt = np.maximum(abs(data["roll_deg"]), abs(data["pitch_deg"]))
            hits = np.flatnonzero((t >= 8) & (tilt >= 15))
            stop = hits[0]+1 if hits.size else len(t)
            c.plot(t[:stop], tilt[:stop], color=color, **style)
            if hits.size:
                t0 = t[stop-1]
                c.scatter(t0, 15, s=35, color=color)
                c.annotate(f"{t0:.3f} s", (t0, 15), xytext=(-65, -15),
                           textcoords="offset points", color=color, weight="bold")
        a.set_ylim(-.28, 10.4)
        b.set_ylim(-.025, 1)
        c.set_xlim(8, 10)
        c.set_ylim(-.5, 16)
        c.axhline(15, color="#8394a6", lw=1, ls=":")
        d.axhspan(0, 2*HOVER, color="#e5f3ee")
        d.axhline(0, color=colors[2], lw=.9)
        d.axhline(2*HOVER, color=colors[2], lw=.9)
        data = series[1]
        d.plot(data["time_s"], data["request_1_N"], ls="--", color=colors[0], label="Requested")
        d.plot(data["time_s"], data["motor_1_N"], lw=2, color=colors[1], label="Applied")
        d.legend(loc="lower right", ncol=2, frameon=False)
        d.set_ylim(-2, 8)
        fig.text(.08, .034, "Ideal and priority pitch curves overlap.  The tilt trace stops at 15°"
                 " as a diagnostic cutoff for the small-angle model.", color="#51657a")
        fig.savefig(out/"comparison.png", dpi=180)
        fig.savefig(out/"comparison.svg")
        plt.close(fig)
