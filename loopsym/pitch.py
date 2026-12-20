"""편집 가능한 멀티콥터 피치 제어기와 비교 실험. python -m loopsym.pitch"""

import argparse
import csv
import hashlib
import json
import math
import platform
from pathlib import Path

from . import (Constant, Diagram, DiscreteIntegrator, Gain, Inport, Mixer,
               Outport, PyFunction, QuadPlant, Saturation, Scope, Step,
               Subsystem, Sum, ZeroOrderHold, __version__, export_json,
               load_json, render_html, run, save_json)

TS = 0.004
END = 8.0
LIMIT = 0.30
# 이름, Iyy [kg m²], t >= 1.5 s 부터 믹서에 더하는 정규화 피치 입력
CASES = (("nominal", .020, 0.), ("bias", .020, .020), ("bias_I130", .026, .020))


def _put(d, block, x, y, *inputs):
    block._pos = (x, y)
    d.add(block)
    for i, src in enumerate(inputs):
        d.connect(src, block[i])
    return block


def _reference():
    d = Diagram()
    steps = [_put(d, Step(t, v, name=f"{v:+} deg"), 70, 60 + i * 115)
             for i, (t, v) in enumerate(((1, 5), (3, -10), (5, 5)))]
    total = _put(d, Sum("+++", name="Steps"), 300, 170, *steps)
    _put(d, Outport(0, name="ref_deg"), 480, 190, total)
    return Subsystem(d, name="Reference")


def _controller(ki):
    """미분은 측정 각속도에만 적용. 이산 적분기는 전진 오일러."""
    d = Diagram()
    ref, angle, rate = [_put(d, Inport(i, name=n), 40, y)
                        for i, (n, y) in enumerate((("ref_deg", 65), ("theta_deg", 160), ("q_deg_s", 335)))]
    diff = _put(d, Sum("+-", name="Error"), 165, 100, ref, angle)
    err = _put(d, Gain(math.pi/180, name="e rad"), 275, 100, diff)
    integ = _put(d, DiscreteIntegrator(TS, name="Integral"), 420, 215, err)
    q = _put(d, Gain(math.pi/180, name="q rad/s"), 275, 325, rate)
    p_term = _put(d, Gain("$Kp", name="Proportional"), 565, 100, err)
    i_term = _put(d, Gain("$Ki", name="Integral gain"), 565, 215, integ)
    d_term = _put(d, Gain("$Kd", name="Damping"), 565, 325, q)
    u = _put(d, Sum("++-", name="P + I - D"), 737, 204, p_term, i_term, d_term)
    _put(d, Outport(0, name="u"), 870, 225, u)
    return Subsystem(d, params={"Kp": .65, "Ki": ki, "Kd": .11}, name="Controller")


def _airframe(iyy):
    d = Diagram()
    u = _put(d, Inport(0, name="pitch"), 65, 135)
    zero = _put(d, Constant(0., name="Roll / yaw"), 50, 35)
    collective = _put(d, Constant(.5, name="Collective"), 50, 260)
    mix = _put(d, Mixer(name="X mixer"), 220, 110, zero, u, zero, collective)
    plant = _put(d, QuadPlant(iyy=iyy, z0=-5., name="Quad X"), 465, 45,
                 *[mix[i] for i in range(4)])
    angle = _put(d, PyFunction("def pitch(w, x, y, z):\n"
                               "    return degrees(asin(max(-1, min(1, 2*(w*y-z*x)))))",
                               name="Pitch from quaternion"),
                 710, 45, *[plant[i] for i in range(4)])
    rate = _put(d, Gain(180/math.pi, name="deg/s"), 750, 210, plant[5])
    _put(d, Outport(0, name="theta_deg"), 935, 75, angle)
    _put(d, Outport(1, name="q_deg_s"), 935, 220, rate)
    return Subsystem(d, name="Airframe")


def build(ki=.55, iyy=.020, bias=.020):
    """기본 편집 모델. 디지털 제어 출력을 4 ms 마다 샘플링하고 유지한다."""
    d = Diagram()
    d.simulation = {"t_end": END, "dt": TS, "solver": "rk4"}
    ref = _put(d, _reference(), 40, 140)
    ctrl = _put(d, _controller(ki), 255, 150, ref)
    hold = _put(d, ZeroOrderHold(TS, name="250 Hz"), 465, 172, ctrl)
    limit = _put(d, Saturation(-LIMIT, LIMIT, name="Limit"), 588, 168, hold)
    offset = _put(d, Step(1.5, bias, name="Bias"), 585, 310)
    cmd = _put(d, Sum("++", name="Applied"), 750, 190, limit, offset)
    air = _put(d, _airframe(iyy), 860, 180, cmd)
    d.connect(air[0], ctrl[1])
    d.connect(air[1], ctrl[2])
    _put(d, Scope(2, ["ref_deg", "pitch_deg"], name="Pitch"), 865, 35, ref, air[0])
    _put(d, Scope(1, ["q_deg_s"], name="Rate"), 865, 310, air[1])
    _put(d, Scope(3, ["raw", "limited", "applied"], name="Input"), 340, 315,
         hold, limit, cmd)
    return d


def _get_controller(graph):
    blocks = [b for b in graph["blocks"] if b["name"] == "Controller" and b["type"] == "Subsystem"]
    if len(blocks) != 1:
        raise ValueError("최상위에 Controller 서브시스템이 하나 필요합니다.")
    return blocks[0]


def with_controller(bd, candidate):
    """편집한 모델에서 Controller만 이식하여 시험 조건을 고정한다."""
    if candidate.get("schema_version", 1) != 1:
        raise ValueError("지원하지 않는 모델 schema_version")
    graph = export_json(bd)
    source, target = _get_controller(candidate), _get_controller(graph)
    inner = source["inner"]
    for kind, count in (("Inport", 3), ("Outport", 1)):
        if sum(b["type"] == kind for b in inner["blocks"]) != count:
            raise ValueError(f"Controller 내부 {kind} 수는 {count} 이어야 합니다.")

    def check_ports(m):
        for b in m["blocks"]:
            if b["type"] in ("Ros2Subscribe", "Ros2Publish", "MavlinkHil", "WorldLink", "Joystick", "Camera"):
                raise ValueError("비교 실험에서는 외부 연동 블록을 사용할 수 없습니다.")
            if b["type"] == "Subsystem":
                check_ports(b["inner"])

    check_ports(inner)
    target.update(inner=inner, params=source["params"])
    return load_json(graph)


def traces(bd):
    scopes = {s.name: s for s in bd.blocks if isinstance(s, Scope)}
    pitch = scopes["Pitch"]
    return {"time_s": pitch.t, "ref_deg": pitch.data[0], "pitch_deg": pitch.data[1],
            "q_deg_s": scopes["Rate"].data[0], "raw": scopes["Input"].data[0],
            "limited": scopes["Input"].data[1], "applied": scopes["Input"].data[2]}


def metrics(data):
    """[1,8) s 전체와 [7,8) s 꼬리 구간. 균일 표본의 좌단 직사각형 합."""
    dt = data["time_s"][1]
    span = slice(round(1/dt), -1)
    tail = slice(round(7/dt), -1)
    err = [r - p for r, p in zip(data["ref_deg"], data["pitch_deg"])]

    def rms(values):
        return math.sqrt(math.fsum(x*x for x in values) / len(values))

    return {"rmse_deg": rms(err[span]),
            "iae_deg_s": dt * math.fsum(map(abs, err[span])),
            "last_1s_mae_deg": dt * math.fsum(map(abs, err[tail])),
            "u_rms": rms(data["limited"][span]),
            "clipped_pct": 100 * sum(abs(v) > LIMIT for v in data["raw"][span]) / len(err[span])}


def check_dynamics(data, iyy):
    """피치 1축의 구간별 등가속도 해와 6자유도 적분 결과를 대조한다."""
    dt = data["time_s"][1]
    theta = rate = angle_err = rate_err = 0.
    for p, q, u in zip(data["pitch_deg"], data["q_deg_s"], data["applied"]):
        # 대칭 quad_x, 순수 피치, 모터 클리핑 없음. +Y축 모멘트 = sum(x_i F_i).
        angle_err = max(angle_err, abs(p - theta))
        rate_err = max(rate_err, abs(q - rate))
        acc = math.degrees(19.62 * .25 * .707107 * u / iyy)
        theta += rate * dt + .5 * acc * dt**2
        rate += acc * dt
    if angle_err > 1e-5 or rate_err > 1e-6:
        raise ValueError(f"1축 해와 불일치 또는 피치 ±90° 범위 이탈 ({angle_err:g} deg, {rate_err:g} deg/s)")
    return {"max_angle_error_deg": angle_err, "max_rate_error_deg_s": rate_err}


def _write_csv(path, rows):
    with path.open("w", encoding="utf-8", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def _plot(out, records, rows, labels):
    import matplotlib as mpl
    from matplotlib.figure import Figure
    colors = ["#245c9f", "#b5441d"]
    with mpl.rc_context({"font.size": 9, "font.family": "DejaVu Sans",
                         "svg.fonttype": "none", "svg.hashsalt": "loopsym-pitch",
                         "axes.spines.top": False, "axes.spines.right": False,
                         "axes.edgecolor": "#a4acb7", "axes.labelcolor": "#243448",
                         "xtick.color": "#38485c", "ytick.color": "#38485c"}):
        fig = Figure(figsize=(10, 6.35))
        axes = fig.subplots(2, 2).flatten()
        fig.subplots_adjust(left=.09, right=.98, top=.85, bottom=.095, wspace=.26, hspace=.5)
        legend = []
        for i, (case, title) in enumerate([("nominal", "(a)  Nominal tracking"),
                                           ("bias", "(b)  Constant input bias"),
                                           ("bias", "(c)  Control effort with bias")]):
            ax = axes[i]
            ax.set_title(title, loc="left", pad=9, fontsize=10, weight="bold", color="#14283e")
            ax.set(xlim=(0, END), xlabel="Time (s)",
                   ylabel="Pitch (deg)" if i != 2 else "Control input (normalized)")
            ax.grid(color="#e5e9ee", linewidth=.65)
            ax.set_axisbelow(True)
            if case == "bias":
                ax.axvline(1.5, color="#737b89", ls=":", lw=1)
            for j, label in enumerate(labels):
                data = records[case, label]
                t = data["time_s"]
                if j == 0 and i != 2:
                    ref, = ax.step(t, data["ref_deg"], where="post", lw=1.05, ls="--",
                                   color="#414953", label="Reference")
                    if i == 0:
                        legend.append(ref)
                line, = ax.plot(t, data["pitch_deg" if i != 2 else "limited"],
                                drawstyle="default" if i != 2 else "steps-post",
                                color=colors[j], lw=1.5 if j == 0 else 1.25, label=label)
                if i == 0:
                    legend.append(line)
        ymin, ymax = axes[0].get_ylim()
        y2, y3 = axes[1].get_ylim()
        for ax in axes[:2]:
            ax.set_ylim(min(ymin, y2), max(ymax, y3))
        fig.legend(handles=legend, loc="upper center", ncol=3, bbox_to_anchor=(.5, .99),
                   frameon=False, handlelength=2.7, columnspacing=2.5)
        ax = axes[3]
        ax.set_title("(d)  Tracking error from 1 to 8 s", loc="left", pad=9,
                     fontsize=10, weight="bold", color="#14283e")
        ax.grid(axis="y", color="#e5e9ee", linewidth=.65)
        ax.set_axisbelow(True)
        for j, label in enumerate(labels):
            bars = ax.bar([i + (j-.5)*.35 for i in range(3)],
                          [row["rmse_deg"] for row in rows if row["controller"] == label],
                          width=.32, color=colors[j])
            ax.bar_label(bars, fmt="%.2f", padding=3, fontsize=8)
        ax.set_xticks([0, 1, 2], ["Nominal", "Bias", "Bias + 30% " + r"$I_{yy}$"])
        ax.set_ylabel("Pitch RMSE (deg)")
        ax.set_ylim(0, max(row["rmse_deg"] for row in rows)*1.2)
        fig.savefig(out / "comparison.png", dpi=300)
        fig.savefig(out / "comparison.svg", metadata={"Date": None})


def study(out, candidate=None):
    """대조군과 후보를 같은 시험 조건에서 실행하고 각 실험을 완전히 저장한다."""
    import matplotlib
    out = Path(out)
    labels = ("PD", "PID" if candidate is None else "Candidate")
    rows, records, checks, grids = [], {}, [], []
    models = {}
    for case, iyy, bias in CASES:
        for label in labels:
            bd = build(0. if label == "PD" else .55, iyy, bias)
            if label == "Candidate":
                bd = with_controller(bd, candidate)
            run(bd)
            data = traces(bd)
            checks.append(dict(case=case, controller=label, **check_dynamics(data, iyy)))
            models[case, label] = bd
            records[case, label] = data
            rows.append(dict(case=case, controller=label, iyy_kg_m2=iyy, bias=bias, **metrics(data)))
            # 적분 간격만 줄인다. 참조 시각과 제어기 주기는 이전과 동일하다.
            for factor in (2, 4):
                fine = load_json(export_json(bd))
                run(fine, dt=TS/factor)
                ref = traces(fine)
                grids.append(dict(case=case, controller=label, dt_s=TS/factor,
                                  **{"max_diff_" + k: max(abs(x-y) for x, y in
                                                          zip(data[k], ref[k][::factor]))
                                     for k in ("pitch_deg", "q_deg_s", "limited")}))
    # 기존 결과, 사용자가 저장한 모델, 다른 연구의 출력물을 덮어쓰지 않는다.
    out.mkdir(parents=True, exist_ok=False)
    for (case, label), bd in models.items():
        stem = case + "_" + label
        save_json(bd, out / (stem + ".json"))
        data = records[case, label]
        with (out / (stem + ".csv")).open("w", encoding="utf-8", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(data)
            writer.writerows(zip(*data.values()))
    render_html(models["bias", labels[1]], out / "editor.html", title="Pitch control",
                embed_scopes=True, local_server=False)
    _write_csv(out / "summary.csv", rows)
    _write_csv(out / "dynamics_check.csv", checks)
    _write_csv(out / "step_refinement.csv", grids)
    _plot(out, records, rows, labels)

    def hashes(paths):
        return {p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(paths)}

    package = Path(__file__).parent
    manifest = {"python": platform.python_version(), "loopsym": __version__,
                "matplotlib": matplotlib.__version__, "solver": "rk4", "dt_s": TS,
                "control_period_s": TS, "end_s": END, "analysis_s": "[1,8)",
                "tail_s": "[7,8)", "integration": "left rectangles",
                "bias_start_s": 1.5, "command_limit": LIMIT,
                "controller_source": "bias_" + labels[1] + ".json",
                "source_sha256": hashes([*package.glob("*.py"), package / "viewer.html"]),
                "output_sha256": hashes(out.iterdir())}
    (out / "manifest.json").write_text(json.dumps(manifest, indent=2), encoding="utf-8")
    return rows


def main(argv=None):
    parser = argparse.ArgumentParser(description="6-DoF quad X 피치 제어기 비교 실험")
    parser.add_argument("--out", type=Path, help="새 결과 폴더 (기본 results/pitch, 재실행 시 자동 번호)")
    parser.add_argument("--candidate", type=Path, help="편집한 모델 JSON에서 Controller만 가져오기")
    args = parser.parse_args(argv)
    candidate = None
    if args.candidate:
        candidate = json.loads(args.candidate.read_text(encoding="utf-8-sig"))
    out = args.out or Path("results/pitch")
    if args.out and out.exists():
        parser.error(f"이미 존재하는 폴더입니다. 새 --out 경로를 지정하세요. {out}")
    n = 1
    while out.exists():
        n += 1
        out = Path(f"results/pitch-{n:02}")
    for row in study(out, candidate):
        print(f"{row['case']:12} {row['controller']:10} RMSE {row['rmse_deg']:.4f} deg")
    print(out.resolve())


if __name__ == "__main__":
    main()
