"""Plot saved C++ verification and isolated-pitch library comparisons."""

from pathlib import Path


def plot(out, refs):
    import matplotlib as mpl
    import matplotlib.pyplot as plt
    import numpy as np

    out, refs = Path(out), Path(refs)
    read = lambda path: np.genfromtxt(path, names=True, delimiter=",")
    old = read(refs/"icaect/pitch_APE.csv")
    t, ref = old["time_s"], old["angle_deg"]
    data = {n: read(out/"isolated"/(n+".csv"))["pitch_deg"]
            for n in ("double", "float", "pid_4ms", "pitch_1ms", "pitch_4ms")}
    colors = ("#162f4c", "#008978", "#cf5a29", "#794ab1")
    names = ("Loopsym", "APE 1 ms", "APE 4 ms", "PX4 PID 4 ms")
    with mpl.rc_context({"font.size": 10, "axes.spines.top": False, "axes.spines.right": False,
                         "axes.edgecolor": "#bfccd7", "text.color": "#142b42", "axes.labelcolor": "#314864",
                         "xtick.color": "#314864", "ytick.color": "#314864"}):
        fig, axes = plt.subplots(2, 2, figsize=(12, 7.8))
        fig.subplots_adjust(left=.078, right=.97, bottom=.13, top=.78, wspace=.22, hspace=.55)
        fig.text(.078, .933, "Pitch control   /   Loopsym to C++", weight="bold", fontsize=19)
        fig.text(.078, .884, "Same pitch plant and disturbances    ·    10° initial pitch    ·    1 ms RK4 plant    ·    Native PX4 v1.16.0 libraries", fontsize=11)
        a, b, c, d = axes.flat
        for ax, title, unit in zip(axes.flat,
                ("Initial recovery", "Generated RK4 loop minus Loopsym",
                 "Strong disturbance at 8 s", "APE response in detail"),
                ("Pitch (deg)", "Difference (microdegrees)", "Pitch (deg)", "Pitch (deg)")):
            ax.set_title(title, loc="left", fontsize=12, weight="bold", pad=8)
            ax.set_xlabel("Time (s)")
            ax.set_ylabel(unit)
            ax.grid(axis="y", lw=.7, color="#dce3ea")
            ax.set_axisbelow(True)
        handles = []
        for j, y in enumerate([ref, data["pitch_1ms"], data["pitch_4ms"], data["pid_4ms"]]):
            for ax in (a, c, d):
                if j == 3 and ax is d:
                    continue
                line, = ax.plot(t, y, lw=1.9, color=colors[j], ls=["--", "-.", "-", "-"][j],
                                zorder=6-j, label=names[j])
                if ax is a:
                    handles.append(line)
        b.plot(t, 1e6*(data["float"]-ref), color="#3c819e", label="float", lw=1.1)
        b.plot(t, 1e6*(data["double"]-ref), color=colors[0], label="double", lw=1.2)
        b.legend(frameon=False, loc="upper left", ncol=2)
        a.set(xlim=(0, 1.3), ylim=(-.45, 10.5))
        b.set_xlim(0, 12)
        c.set(xlim=(8, 8.5), ylim=(-.2, 2.4))
        d.set(xlim=(8, 8.5), ylim=(-.01, .22))
        fig.legend(handles, names, loc="upper right", bbox_to_anchor=(.975, .968), frameon=False,
                   ncol=4, columnspacing=1.35)
        fig.text(.078, .033, "APE 1 ms and 4 ms use the generated pitch controller with a bounded PID override. "
                 "This test excludes Gazebo, the PX4 scheduler and sensor noise.", color="#52647b", fontsize=9.5)
        fig.savefig(out/"pitch.png", dpi=155)
        fig.savefig(out/"pitch.svg")
        plt.close(fig)
