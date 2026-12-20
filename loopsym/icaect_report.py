"""Publication figures for the Loopsym ICAECT 2021 experiment."""

import matplotlib as mpl
from matplotlib.figure import Figure

BLUE, ORANGE, GREEN, INK = "#165b9f", "#bb4b22", "#008176", "#253648"
THEME = {"font.size": 9, "font.family": "DejaVu Sans", "svg.fonttype": "none",
         "svg.hashsalt": "loopsym-icaect", "axes.spines.top": False, "axes.spines.right": False,
         "axes.edgecolor": "#b2bfca", "axes.labelcolor": INK, "xtick.color": INK,
         "ytick.color": INK, "axes.titlecolor": INK, "path.simplify_threshold": .015}


def _panel(ax, title, unit, left=0):
    ax.set_title(title, loc="left", fontweight="bold", fontsize=10, pad=9)
    ax.set(xlim=(left, 12), ylabel=unit, xlabel="Time (s)")
    ax.set_xticks([0, 2, 3, 4, 6, 8, 10, 12] if not left else [3, 4, 6, 8, 10, 12])
    ax.grid(color="#e3e9ef", lw=.6)
    ax.set_axisbelow(True)
    for t in (3, 8):
        ax.axvline(t, lw=.9, ls=":", color="#737d89", zorder=1)


def _trace(ax, data, key, label, color=BLUE, style="-", width=1.35):
    ax.plot(data["time_s"], data[key], color=color, ls=style, label=label, lw=width)


def _save(fig, out, name):
    fig.savefig(out / (name + ".png"), dpi=300)
    fig.savefig(out / (name + ".svg"), metadata={"Date": None})


def attitude(out, axes):
    """Panels mapped to the measured quantities in Figures 4 through 12."""
    roll, pitch, yaw = axes["Roll"], axes["Pitch"], axes["Yaw"]
    with mpl.rc_context(THEME):
        fig = Figure(figsize=(12.6, 8.8))
        axs = fig.subplots(3, 3).flatten()
        fig.subplots_adjust(left=.072, right=.983, bottom=.068, top=.869, hspace=.63, wspace=.34)
        fig.text(.027, .95, "Adaptive perturbation estimation and attitude recovery",
                 weight="bold", fontsize=15, color=INK)
        fig.text(.027, .917, "ICAECT 2021   /   APE-DSC     •     Coupled attitude model     •     "
                 "Ideal acceleration     •     Disturbance changes at 3 s and 8 s",
                 fontsize=10, color="#526378")
        for i, (data, title) in enumerate(((pitch, "04   Pitch disturbance"),
                                            (yaw, "05   Yaw disturbance"))):
            _panel(axs[i], title, "Angular accel. (rad/s²)")
            _trace(axs[i], data, "estimate_rad_s2", "Estimate", BLUE, width=1.65)
            _trace(axs[i], data, "xi_rad_s2", "Applied", ORANGE, "--", 1.)
        _panel(axs[2], "06   Adaptive gains", "Gain Γ")
        _trace(axs[2], roll, "gamma", "Roll", BLUE, width=1.9)
        _trace(axs[2], pitch, "gamma", "Pitch", ORANGE, "--", 1.)
        _trace(axs[2], yaw, "gamma", "Yaw", GREEN)
        _panel(axs[3], "07   Roll and pitch", "Angle (deg)")
        _panel(axs[4], "08   Yaw", "Angle (deg)")
        _panel(axs[5], "09   Roll and pitch inputs", "Force difference (N)")
        _panel(axs[6], "10   Yaw input", "Moment (N m)")
        _panel(axs[7], "11   Pitch surfaces", "Surface value")
        _panel(axs[8], "12   Yaw surfaces", "Surface value")
        for ax in axs[3:5]:
            ax.axhline(0, color=INK, lw=.85, ls=":", label="Target")
        _trace(axs[3], roll, "angle_deg", "Roll", BLUE, width=2)
        _trace(axs[3], pitch, "angle_deg", "Pitch", ORANGE, "--", 1.)
        _trace(axs[4], yaw, "angle_deg", "Yaw", GREEN)
        _trace(axs[5], roll, "U_N", "U2", BLUE, width=2)
        _trace(axs[5], pitch, "U_N", "U3", ORANGE, "--", 1.)
        _trace(axs[6], yaw, "U_Nm", "U4", GREEN)
        for i, data in ((7, pitch), (8, yaw)):
            _trace(axs[i], data, "sigma", "σ", BLUE)
            _trace(axs[i], data, "s", "s", ORANGE, "--")
        for ax in axs:
            ax.legend(loc="best", framealpha=.88, edgecolor="none", fontsize=8, ncol=1)
        _save(fig, out, "attitude")


def comparison(out, pitch):
    with mpl.rc_context(THEME):
        fig = Figure(figsize=(10.8, 6.7))
        axes = fig.subplots(2, 2).flatten()
        fig.subplots_adjust(left=.092, right=.975, bottom=.095, top=.815, hspace=.54, wspace=.26)
        fig.text(.04, .94, "Pitch recovery under time-varying disturbances", color=INK,
                 fontsize=15, weight="bold")
        fig.text(.04, .896, "Single-axis simulation     •     Local baseline gains     •     "
                 "Ideal actuator     •     Vertical lines mark disturbance changes", color="#526378")
        _panel(axes[0], "(a)   Response from 10°", "Pitch (deg)")
        _panel(axes[1], "(b)   Pitch after disturbance onset", "Pitch (deg)", 2.85)
        _panel(axes[2], "(c)   APE-DSC acceleration feedback", "Pitch (deg)", 2.85)
        _panel(axes[3], "(d)   Controller output", "U3 (N)", 2.85)
        for key, name, color in (("PID", "PID", "#67788c"), ("SMC", "SMC", GREEN),
                                 ("STSMC", "STSMC", ORANGE), ("APE", "APE-DSC", BLUE)):
            _trace(axes[0], pitch[key], "angle_deg", name, color)
            if key != "PID":
                _trace(axes[1], pitch[key], "angle_deg", name, color)
            if key in ("STSMC", "APE"):
                _trace(axes[3], pitch[key], "U_N", name, color)
        _trace(axes[2], pitch["APE"], "angle_deg", "Ideal acceleration", BLUE)
        _trace(axes[2], pitch["Estimated"], "angle_deg", "Estimated acceleration", ORANGE, "--")
        for ax in axes[1:]:
            values = [y for line in ax.lines if len(line.get_xdata()) > 2
                      for x, y in zip(line.get_xdata(), line.get_ydata()) if x >= 2.85]
            pad = .1 * (max(values)-min(values))
            ax.set_ylim(min(values)-pad, max(values)+pad)
        for ax in axes:
            ax.legend(framealpha=.88, edgecolor="none", fontsize=8, ncol=2)
        _save(fig, out, "pitch_comparison")


def allocation(out, data):
    with mpl.rc_context(THEME):
        fig = Figure(figsize=(10.2, 5.8))
        fig.subplots_adjust(left=.09, right=.976, top=.78, bottom=.118, hspace=.45)
        top, bottom = fig.subplots(2, 1)
        fig.text(.038, .928, "Can the four motors deliver the requested inputs?", weight="bold",
                 fontsize=15, color=INK)
        fig.text(.038, .874, f"Equation (2)     /     Fixed total thrust of {data['U1_N'][0]:.3f} N     •     "
                 "Nonnegative thrust only     •     No upper bound or feedback into the simulation",
                 fontsize=9.5, color="#526378")
        t = data["time_s"]
        need, fixed = data["U1_min_N"], data["U1_N"]
        _panel(top, "(a)   Thrust needed for the commanded moments", "Total thrust (N)")
        top.set_xlabel("")
        top.plot(t, need, color=BLUE, lw=1.45, label="Minimum feasible thrust")
        top.plot(t, fixed, color=INK, lw=1.0, ls="--", label="Fixed thrust (mg)")
        top.fill_between(t, fixed, need, where=data["negative_request"], color=ORANGE,
                         alpha=.3, label="Shortfall", interpolate=True)
        top.legend(loc="upper left", ncol=3, fontsize=8.5, framealpha=.95, edgecolor="none")
        top.set_ylim(top=max(need)*1.2)
        _panel(bottom, "(b)   Lowest signed motor request", "Motor thrust (N)")
        values = [min(row) for row in zip(*(data[f"F{i}_N"] for i in range(1, 5)))]
        bottom.axhline(0, color=INK, ls="--", lw=1)
        bottom.plot(t, values, color=BLUE, lw=1.45)
        bottom.fill_between(t, 0., values, where=data["negative_request"], color=ORANGE,
                            alpha=.35, label="Negative request", interpolate=True)
        bottom.legend(loc="lower left", framealpha=.95, edgecolor="none")
        _save(fig, out, "allocation")
