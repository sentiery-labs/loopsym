"""수치해석, 연구 모델 파일, 제어기 교체에 대한 독립 검증."""

import json
import math
import shutil
import subprocess
from pathlib import Path

import pytest

from loopsym import (Constant, Diagram, Integrator, PyFunction, QuadPlant, Scope,
                     Simulator, Step, Sum, ZeroOrderHold, export_json, load_json,
                     render_html, run, run_simulation, save_json)
from loopsym.__main__ import _load_bundled
from loopsym.pitch import TS, build, check_dynamics, metrics, traces, with_controller


def test_step_area_and_boundary_convention():
    bd = Diagram()
    total = bd.add(Sum("+++"))
    for i, (time, value) in enumerate(((.2, 1.), (.237, 2.), (.25, -1.))):
        bd.connect(bd.add(Step(time, value)), total[i])
    x = bd.add(Integrator())
    s = bd.add(Scope(2))
    bd.connect(total, x)
    bd.connect(total, s[0])
    bd.connect(x, s[1])
    run(bd, .4, .1)
    assert s.data[0] == [0, 0, 1, 2, 2]
    assert s.data[1] == pytest.approx([0, 0, 0, .176, .376], abs=1e-14)


def test_step_nested_rk4_and_no_extra_evaluation():
    bd = Diagram()
    u = bd.add(Step(.1))
    a = bd.add(PyFunction(func=lambda t, v: v * math.sqrt(.3 - min(.3, t)) if t <= .3000001
                          else pytest.fail("t_end 초과")))
    x = bd.add(Integrator())
    s = bd.add(Scope())
    bd.connect(u, a)
    bd.connect(a, x)
    bd.connect(x, s)
    run(bd, .3, .1)
    assert s.data[0][1] == 0.
    assert s.data[0][-1] > 0.


def test_full_pi_trace_against_partial_fractions():
    # y(s)=(3s+2)/(s*(s^3+2s^2+4s+2)) 에 대한 독립적인 단위 계단 응답.
    import cmath
    bd = load_json(_load_bundled("pi"))
    run(bd, 10., .01)
    s = next(b for b in bd.blocks if isinstance(b, Scope))
    # 실근은 Newton 방법으로 구하고, 나머지 두 근은 2차식으로 계산.
    a = -.6
    for _ in range(8):
        a -= (a**3 + 2*a*a + 4*a + 2) / (3*a*a + 4*a + 4)
    b = (-(2+a) + cmath.sqrt((2+a)**2 + 8/a)) / 2
    poles = [a, b, b.conjugate()]

    def exact(t):
        if t <= 1.:
            return 0.
        return 1 + sum((3*p+2)*cmath.exp(p*(t-1)) / (p*(3*p*p+4*p+4)) for p in poles).real

    assert max(abs(y - exact(t)) for t, y in zip(s.t, s.data[1])) < 2e-9


def test_rerun_reset_timing_and_settings_roundtrip(tmp_path):
    bd = Diagram()
    z = bd.add(ZeroOrderHold(.004))
    x = bd.add(Integrator())
    s = bd.add(Scope())
    bd.connect(bd.add(Step(.003)), z)
    bd.connect(z, x)
    bd.connect(x, s)
    sim = Simulator(bd)
    sim.run(.016, .002)
    previous = s.data
    sim.run()
    assert previous == s.data and len(s.t) == 9
    assert s.data[0][-1] == pytest.approx(.012)
    path = tmp_path / "saved.json"
    save_json(bd, path)
    restored = load_json(path)
    run(restored)
    assert restored.blocks[2].data == previous
    assert json.loads(run_simulation(export_json(restored)))["time"] == s.t
    assert restored.simulation == {"dt": .002, "t_end": .016, "solver": "rk4"}
    with pytest.raises(ValueError, match="schema_version"):
        load_json(dict(export_json(bd), schema_version=2))
    with pytest.raises(ValueError, match="rk4"):
        load_json(dict(export_json(bd), simulation={"solver": "euler"}))


@pytest.mark.parametrize("end,dt", [(-.1, .1), (1, 0.), (1, math.nan), (math.inf, .1), (.125, .1)])
def test_bad_grid_is_not_silently_rounded(end, dt):
    with pytest.raises(ValueError):
        run(Diagram(), end, dt)


def test_reject_nonfinite_and_duplicate_scope_paths():
    bd = Diagram()
    x = bd.add(Constant(1.))
    s = bd.add(Scope(name="pitch"))
    bd.connect(x, s)
    bad = export_json(bd)
    bad["blocks"][0]["params"]["value"] = math.inf
    assert "발산" in json.loads(run_simulation(bad, 1, .01))["errors"][0]
    bd.connect(x, bd.add(Scope(name="pitch")))
    assert "중복" in json.loads(run_simulation(export_json(bd), 1, .01))["errors"][0]


def test_payload_and_legacy_hover_model():
    bd = Diagram()
    plant = bd.add(QuadPlant(m=1.3))
    x = plant.initial()
    assert plant.derivative(0., [.5]*4, x)[12] == pytest.approx(9.81 - 9.81/1.3)
    assert plant.derivative(0., [.65]*4, x)[12] == pytest.approx(0.)
    legacy = export_json(bd)
    del legacy["blocks"][0]["params"]["max_thrust"]
    del legacy["simulation"], legacy["schema_version"]
    restored = load_json(legacy)
    assert restored.blocks[0].derivative(0., [.5]*4, x)[12] == pytest.approx(0.)
    assert export_json(restored)["blocks"][0]["params"]["max_thrust"] == pytest.approx(2*1.3*9.81)


def test_pitch_analytic_solution_and_candidate_isolation(tmp_path):
    template = _load_bundled("pitch")
    ctrl = next(b for b in template["blocks"] if b["name"] == "Controller")
    ctrl["params"]["Ki"] = 0.
    next(b for b in template["blocks"] if b["name"] == "Bias")["params"]["height"] = 0.
    bd = with_controller(build(), template)
    run(bd)
    data = traces(bd)
    assert len(data["time_s"]) == 2001
    assert check_dynamics(data, .02)["max_angle_error_deg"] < 1e-8
    # PD + 일정 바이어스의 평형 오차 = |bias|/Kp. 외부 Bias 편집이 전파되면 실패.
    assert metrics(data)["last_1s_mae_deg"] == pytest.approx(math.degrees(.02/.65), abs=1e-6)
    out = tmp_path / "editor.html"
    render_html(bd, out, embed_scopes=True, local_server=False)
    html = out.read_text(encoding="utf-8")
    assert "const SERVER_KEY = /*__SERVER_KEY__*/null;" in html
    assert "const EMBEDDED_SCOPES = {" in html
    assert json.loads(html.split("const SIM_DEFAULTS = ")[1].split(";")[0])["dt"] == TS
    ctrl["inner"]["blocks"].pop()
    with pytest.raises(ValueError, match="Outport"):
        with_controller(build(), template)


@pytest.mark.skipif(not shutil.which("node"), reason="Node.js 필요")
def test_viewer_save_load_and_python_codegen():
    from examples.ex12_sentiery_world import build as world_model
    world, *_ = world_model(camera=False)
    payload = {"model": export_json(build()), "world": export_json(world)}
    out = subprocess.run(["node", str(Path(__file__).with_name("viewer_model.mjs"))],
                         input=json.dumps(payload), capture_output=True, encoding="utf-8", timeout=30)
    assert out.returncode == 0, out.stderr
    result = json.loads(out.stdout)
    bd = load_json(json.loads(result["saved"]))
    run(bd)
    assert len(traces(bd)["time_s"]) == 4001
    assert metrics(traces(bd))["last_1s_mae_deg"] == pytest.approx(math.degrees(.02/.65))
    # 이 테스트가 직접 생성한 모델의 코드만 실행한다.
    ns = {}
    exec(result["code"], ns)
    assert traces(ns["bd"]) == traces(bd)
