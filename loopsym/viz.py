"""loopsym.viz — 다이어그램 구조를 눈으로 보기.

export_json(bd)        : 블록/와이어/자동배치 좌표를 dict 로
render_html(bd, path)  : viewer.html 템플릿에 모델을 심어 단독 HTML 생성.
                         브라우저에서 블록을 드래그하고, 와이어를 다시 잇고,
                         파라미터를 고치고, 그 자리에서 재시뮬레이션할 수 있다.
"""

import json
import os
from html import escape

from .core import Port
from .sim import simulation_settings

# 뷰어/직렬화에 내보낼 파라미터 이름 (블록 타입별)
_PARAMS = {
    "Constant": ["value"],
    "Step": ["t_on", "height"],
    "Sine": ["amp", "freq_hz", "phase"],
    "Gain": ["k"],
    "Sum": ["signs"],
    "Product": ["ops"],
    "Saturation": ["lo", "hi"],
    "PyFunction": ["expr", "n_in", "n_out"],
    "Integrator": ["x0"],
    "TransferFunction": ["num", "den"],
    "Scope": ["n_in", "labels"],
    "Inport": ["index"],
    "Outport": ["index"],
    "Subsystem": [],           # params 자리에는 mask 를 내보낸다 (아래 특례)
    "UnitDelay": ["st", "x0"],
    "DiscreteIntegrator": ["st", "x0"],
    "DiscreteTransferFunction": ["num", "den", "st"],
    "ZeroOrderHold": ["st"],
    "Mux": ["n_in"],
    "Demux": ["n_out"],
    "Ros2Subscribe": ["topic", "msg_type", "fields", "st", "defaults"],
    "Ros2Publish": ["topic", "msg_type", "fields"],
    # 드론 팔레트 (drone.py, CLD-P65)
    "QuadPlant": ["frame", "m", "g", "ixx", "iyy", "izz", "arm", "c_m",
                  "roll0", "pitch0", "yaw0", "z0", "ground", "max_thrust"],
    "PID": ["kp", "ki", "kd", "st", "lim"],
    "AttitudeController": ["roll_p", "pitch_p", "yaw_p", "yaw_w"],
    "RateController": ["st"],
    "PositionController": ["st"],
    "QuadXMixer": [],
    "Mixer": ["frame"],
    "EulerToQuat": [],
    "QuatAttitudeError": ["yaw_w"],
    "AccelToAttitude": ["hover", "thr_min"],
    # 센서 팔레트 (sensors.py, CLD-P62 — fidelity 규약)
    "IMU": ["fidelity", "gyro_bias", "gyro_nd", "accel_bias", "accel_nd",
            "g", "seed", "st"],
    "Rangefinder": ["fidelity", "max_range", "noise_sd", "seed", "st", "link"],
    "Camera": ["fidelity", "width", "height", "hfov_deg", "fmt", "every", "mount",
               "save_dir", "save_every", "link", "st"],
    # 상태추정 팔레트 (estimation.py, CLD-P64)
    "ComplementaryFilter": ["kp", "ki", "st"],
    # 항법 팔레트 (navigation.py)
    "WaypointManager": ["waypoints", "radius", "st"],
    # 게임패드 (joystick.py)
    "Joystick": ["deadzone", "idle_thrust", "mode_btns", "st"],
    # MAVLink HIL (mavlink.py, CLD-P41)
    "MavlinkHil": ["st", "px4dir", "autostart", "takeoff_at", "transport"],
    # 3D 월드 연동 (world.py — fidelity "world", docs/world_link_protocol.md)
    "WorldLink": ["host", "port", "st", "n_motors", "stop_on_collision",
                  "connect_timeout", "hello_timeout", "frame_timeout"],
}


def _auto_layout(bd):
    """왼쪽에서 오른쪽으로 층(layer)을 나눠 좌표를 정한다 = 신호 흐름 순서.

    피드백 와이어만 층 계산에서 빼고(그림에서 되돌아가는 선), 나머지로
    최장경로 층을 매긴다. 피드백 판정: 상태블록(feedthrough=False)의 출력
    와이어 중 '목적지에서 소스로 되돌아올 수 있는' 것 — 모든 사이클은
    상태블록을 지나므로(대수루프 검사 보장) 이것만 빼면 DAG 가 된다.
    이래야 플랜트가 실행순서(항상 먼저)가 아니라 신호사슬 끝(맨 오른쪽)에 놓인다.
    """
    try:
        order = bd.compile()
    except Exception:            # 미완성(미연결) 다이어그램도 배치는 돼야 한다
        order = list(bd.blocks)
    fwd = {b: set() for b in bd.blocks}          # 전체 와이어 그래프
    for dst, src in bd.wires.items():
        fwd[src.block].add(dst.block)

    def reaches(a, b):                           # a 에서 b 로 갈 수 있는가
        seen, stack = set(), [a]
        while stack:
            n = stack.pop()
            if n is b:
                return True
            if n in seen:
                continue
            seen.add(n)
            stack.extend(fwd[n])
        return False

    dag = {b: set() for b in bd.blocks}          # 피드백 제외 순방향 그래프
    for dst, src in bd.wires.items():
        s, d = src.block, dst.block
        if not s.feedthrough and reaches(d, s):
            continue                              # 피드백 — 층 계산에서 제외
        dag[s].add(d)

    layer = {b: 0 for b in bd.blocks}
    for _ in range(len(bd.blocks)):              # 최장경로 (DAG 라 수렴)
        changed = False
        for s, dsts in dag.items():
            for d in dsts:
                if layer[d] < layer[s] + 1:
                    layer[d] = layer[s] + 1
                    changed = True
        if not changed:
            break
    cols = {}
    pos = {}
    for b in order:
        if getattr(b, "_pos", None):        # load_json 등으로 좌표가 지정된 블록은 존중
            pos[b] = b._pos
            continue
        row = cols.get(layer[b], 0)
        cols[layer[b]] = row + 1
        pos[b] = (60 + layer[b] * 190, 60 + row * 120)
    return pos


def export_json(bd, *, t_end=None, dt=None):
    """최상위 모델에서만 실행 조건을 관리한다."""
    return {"schema_version": 1, "simulation": simulation_settings(bd, t_end, dt),
            **_export_graph(bd)}


def _export_graph(bd):
    pos = _auto_layout(bd)
    idx = {b: i for i, b in enumerate(bd.blocks)}
    blocks = []
    for b in bd.blocks:
        cls = type(b).__name__
        params = {}
        for p in _PARAMS.get(cls, []):
            v = getattr(b, p, None)
            params[p] = v
        if cls == "PyFunction" and b.expr is None:
            params["expr"] = None   # callable 은 뷰어에서 실행 불가 표시
        for p, ref in getattr(b, "_mask_refs", {}).items():
            if p in params:         # 마스크 원본 "$이름" 복원 (치환 값 대신) — 라운드트립 유지
                params[p] = ref
        if cls == "Subsystem":
            params = dict(b.mask)   # 마스크 파라미터가 뷰어의 편집 대상
        entry = {
            "id": idx[b], "type": cls, "name": b.name,
            "n_in": b.n_in, "n_out": b.n_out,
            "params": params,
            "x": pos[b][0], "y": pos[b][1],
        }
        if cls == "Subsystem":
            entry["inner"] = _export_graph(b.inner)
        blocks.append(entry)
    meta = getattr(bd, "_wire_meta", {})     # 뷰어의 수동 배선 꼭짓점 (load_json 이 채움)
    wires = []
    for d, s in bd.wires.items():
        w = {"src": [idx[s.block], s.index], "dst": [idx[d.block], d.index]}
        if d in meta:
            w["pts"] = meta[d]
        wires.append(w)
    return {"blocks": blocks, "wires": wires}


def save_json(bd, path, *, t_end=None, dt=None):
    """모델을 JSON 파일로 저장 (뷰어의 '열기'와 호환)."""
    path = os.path.abspath(path)
    content = json.dumps(export_json(bd, t_end=t_end, dt=dt), ensure_ascii=False,
                         indent=1, allow_nan=False)
    with open(path, "w", encoding="utf-8") as f:
        f.write(content)
    return path


def load_json(src):
    """JSON(경로/dict) → Diagram. export_json / 뷰어 '저장'의 역방향.

    주의: 파이썬에서 마스크는 생성 시점 치환이므로, JSON 의 "$이름" 문자열은
    Subsystem 생성 때 params 로 채워진다.
    """
    from . import blocks as _blocks
    from .core import Diagram

    if isinstance(src, (str, os.PathLike)):
        with open(src, encoding="utf-8") as f:
            src = json.load(f)
    if src.get("schema_version", 1) != 1:
        raise ValueError("지원하지 않는 모델 schema_version")

    def build(j):
        d = Diagram()
        byid = {}
        for bj in j["blocks"]:
            if bj["id"] in byid:
                raise ValueError(f"중복 블록 id {bj['id']}")
            cls_name, params = bj["type"], dict(bj.get("params") or {})
            if cls_name == "QuadPlant" and "max_thrust" not in params:
                # 구형 JSON 의 추력 보정값을 한번만 복원하고 이후에는 고정.
                params["max_thrust"] = 2 * params.get("m", 1.) * params.get("g", 9.81)
            if cls_name == "Subsystem":
                inner = build(bj["inner"])
                b = _blocks.Subsystem(inner, params=params or None, name=bj["name"])
            elif cls_name == "Inport":
                b = _blocks.Inport(params.get("index", 0), name=bj["name"])
            elif cls_name == "Outport":
                b = _blocks.Outport(params.get("index", 0), name=bj["name"])
            else:
                cls = getattr(_blocks, cls_name, None)
                if cls is None and cls_name.startswith("Ros2"):
                    from . import ros2 as _ros2
                    cls = getattr(_ros2, cls_name, None)
                if cls is None:
                    from . import drone as _drone
                    from . import sensors as _sensors
                    from . import estimation as _estimation
                    from . import navigation as _navigation
                    from . import joystick as _joystick
                    from . import mavlink as _mavlink
                    from . import world as _world
                    from .core import Block as _Block
                    cls = (getattr(_drone, cls_name, None)
                           or getattr(_sensors, cls_name, None)
                           or getattr(_estimation, cls_name, None)
                           or getattr(_navigation, cls_name, None)
                           or getattr(_joystick, cls_name, None)
                           or getattr(_mavlink, cls_name, None)
                           or getattr(_world, cls_name, None))
                    if not (isinstance(cls, type) and issubclass(cls, _Block)):
                        cls = None
                if cls is None:
                    raise ValueError(f"알 수 없는 블록 타입: {cls_name}")
                if cls_name == "PyFunction" and params.get("expr") is None:
                    raise ValueError(
                        f"'{bj['name']}': callable PyFunction 은 JSON 으로 복원 불가 — expr 문자열 사용")
                b = cls(name=bj["name"], **params)
            b._pos = (bj.get("x", 0), bj.get("y", 0))   # 뷰어 좌표 보존
            byid[bj["id"]] = d.add(b)
        d._wire_meta = {}                    # 수동 배선 좌표 보존 (엔진 의미론과 무관)
        for w in j["wires"]:
            s, ds = w["src"], w["dst"]
            d.connect(byid[s[0]][s[1]], byid[ds[0]][ds[1]])
            if w.get("pts"):
                d._wire_meta[Port(byid[ds[0]], ds[1])] = [list(p) for p in w["pts"]]
        return d

    model = build(src)
    if "simulation" in src:
        model.simulation = dict(src["simulation"])
        model.simulation = simulation_settings(model)
    return model


# 뷰어에 심는 엔진 소스 — 뷰어의 Pyodide 가 이 파일들을 그대로 임포트해서 돌린다.
# (JS 시뮬 엔진 복제본은 2026-07 에 폐기: 실행은 파이썬 한 곳뿐, README 참조)
_ENGINE_FILES = ["__init__.py", "core.py", "blocks.py", "sim.py", "viz.py", "webapi.py",
                 "realtime.py", "ros2.py", "drone.py", "sensors.py", "estimation.py",
                 "navigation.py", "joystick.py", "mavlink.py", "world_protocol.py", "world.py"]


def _engine_sources():
    here = os.path.dirname(__file__)
    out = {}
    for fname in _ENGINE_FILES:
        with open(os.path.join(here, fname), encoding="utf-8") as f:
            out[fname] = f.read()
    return out


def _collect_scopes(bd, prefix=""):
    """실행이 끝난 다이어그램의 Scope 표본을 뷰어 결과 형식으로 모은다.

    반환: {time, signals:{경로:[[ch..]..]}, labels:{경로:[..]}} (webapi 결과와 동형).
    브라우저에서 재실행할 수 없는 모델(MavlinkHil 등)의 HTML 에 '방금 실행'의
    파형을 그대로 심어, 열면 바로 보이게 한다."""
    from .blocks import Scope, Subsystem
    scopes = {"time": [], "signals": {}, "labels": {}}
    for b in bd.blocks:
        if isinstance(b, Subsystem):
            inner = _collect_scopes(b.inner, prefix + b.name + "/")
            scopes["signals"].update(inner["signals"])
            scopes["labels"].update(inner["labels"])
            if inner["time"] and not scopes["time"]:
                scopes["time"] = inner["time"]
        elif isinstance(b, Scope) and any(b.data):
            disp = prefix + b.name
            scopes["signals"][disp] = [list(ch) for ch in b.data]
            scopes["labels"][disp] = list(b.labels)
            if not scopes["time"]:
                scopes["time"] = list(b.t)
    return scopes


def render_html(bd, path, title="loopsym viewer", t_end=None, dt=None,
                save_name=None, embed_scopes=False, local_server=True):
    """모델을 심은 단독 HTML 파일을 만든다. 반환: 절대 경로.

    t_end/dt 를 주면 뷰어 툴바 기본값으로 심는다 — dt 는 모델의 이산
    샘플타임의 약수여야 실행이 된다 (예: 드론 체인은 dt=0.004).
    save_name 을 주면 뷰어 '저장' 이 그 파일명으로 내려받는다 (과제 제출용).
    embed_scopes 면 이미 실행된 bd 의 Scope 표본을 심어, HTML 을 열면 바로
    파형이 보인다 (브라우저 재실행 불가한 MavlinkHil 모델용).
    공유용 HTML 은 local_server=False 로 만들어 로컬 서버 키를 제외한다."""
    template = os.path.join(os.path.dirname(__file__), "viewer.html")
    with open(template, encoding="utf-8") as f:
        html = f.read()
    payload = export_json(bd, t_end=t_end, dt=dt)
    title = escape(title)
    model = json.dumps(payload, ensure_ascii=False, allow_nan=False).replace("</", "<\\/")
    html = html.replace("/*__MODEL_JSON__*/null", model)
    if embed_scopes:
        scopes = json.dumps(_collect_scopes(bd), ensure_ascii=False, allow_nan=False).replace("</", "<\\/")
        html = html.replace("/*__SCOPES_JSON__*/null", scopes)
    html = html.replace("/*__SIM_DEFAULTS__*/null", json.dumps(payload["simulation"]))
    if save_name:
        html = html.replace("/*__SAVE_NAME__*/null", json.dumps(save_name).replace("</", "<\\/"))
    # 로컬 서버 접속 키 (auth.py) — 이 HTML 은 남에게 공개하지 말 것.
    if local_server:
        from .auth import server_key
        html = html.replace("/*__SERVER_KEY__*/null", json.dumps(server_key()))
    html = html.replace("__TITLE__", title)
    # 엔진 소스 주입은 반드시 마지막 — 심은 viz.py 안에도 위 표식 문자열들이 있어서
    # 뒤에 치환하면 심은 소스(=JS 문자열)가 깨진다.
    # "</" 는 "<\/" 로 — 소스 안의 문자열이 </script> 로 오인되는 것 방지
    sources = json.dumps(_engine_sources(), ensure_ascii=False).replace("</", "<\\/")
    html = html.replace("/*__BLOCKSIM_SRC__*/null", sources)
    html = (
        "<!doctype html>\n<html lang=\"ko\">\n<head>\n"
        f"<meta charset=\"utf-8\">\n<meta name=\"viewport\" content=\"width=device-width, initial-scale=1\">\n"
        f"<title>{title}</title>\n</head>\n<body>\n" + html + "\n</body>\n</html>\n"
    )
    path = os.path.abspath(path)
    with open(path, "w", encoding="utf-8") as f:
        f.write(html)
    return path
