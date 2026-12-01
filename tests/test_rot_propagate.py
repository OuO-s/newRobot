#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""启动定标『是否连带码旋转』(gate.rot_propagate)与 θ基座 可判读性 —— 离线回归。

用替身(相机会话/measure_marker_base/手眼/机器人/IK)驱动**真实的
align_gate**,不连硬件: 验证开关关时码姿态噪声既不被传播、也不致拒停,
开关开时原行为逐项保留;码 x 轴≈基座 Z 轴(平放的码)时不再显示/不再拿
θ基座 做失败分型。
配置存储指向临时副本(真实 flow_data 只读,收尾核指纹)。
用法: /usr/bin/python3 -I tests/test_rot_propagate.py"""
import hashlib
import json
import math
import shutil
import site
import sys
import tempfile
import threading
from pathlib import Path

sys.path.append(site.getusersitepackages())     # -I 隔离模式下补回依赖目录
WEB = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(WEB))

import numpy as np                              # noqa: E402

import flow                                    # noqa: E402
import flow_store                              # noqa: E402

RESULTS = []


def report(name, ok, info=""):
    RESULTS.append((name, bool(ok)))
    print(f"[{'PASS' if ok else 'FAIL'}] {name}  {info}")


# ---------- 配置存储指向临时副本 ----------
tmp = Path(tempfile.mkdtemp(prefix="flowrot_"))
shutil.copytree(WEB / "flow_data" / "flows", tmp / "flows")
shutil.copy(WEB / "flow_data" / "flow_active.json", tmp / "flow_active.json")
REAL_FLOWS, REAL_ACTIVE = flow_store.FLOWS_DIR, flow_store.ACTIVE_MARK_PATH
flow_store.FLOWS_DIR = tmp / "flows"
flow_store.ACTIVE_MARK_PATH = tmp / "flow_active.json"


def real_active_sha():
    name = json.loads(REAL_ACTIVE.read_text(encoding="utf-8")).get("name", "")
    p = REAL_FLOWS / f"{name}.json"
    return hashlib.sha256(p.read_bytes()).hexdigest() if p.is_file() else "missing"


sha_before_all = real_active_sha()


def axis_rot(axis, deg):
    a = np.asarray(axis, float)
    a = a / np.linalg.norm(a)
    th = math.radians(deg)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(th) * K + (1 - math.cos(th)) * K @ K


R_FLAT = np.eye(3)                              # 码 x 轴 = 基座 X(水平)
R_VERT = np.array([[0.0, -1.0, 0.0], [0.0, 0.0, -1.0], [1.0, 0.0, 0.0]])
# ↑ 列: x=[0,0,1](沿基座 Z=横向轴) y=[-1,0,0] z=[0,-1,0](法线朝 -Y=向上)
#    —— 平放的码,右臂裁剪取料位码的姿态(臂基座系 y 是上下高度轴)
REF_P = [0.0, 0.3, 0.0]


def wp(x, y, z):
    return {"joints_deg": [x, y, z, 0.0, 0.0, 0.0, 0.0],
            "end_pose": {"position": [x, y, z],
                         "orientation": [0.0, 0.0, 0.0, 1.0]}}


def mk_cfg(rot_propagate=True, R_ref=None, iterations=2, tol_yaw=1.0,
           ignore_y=False, rot_axis="any", mode="startup"):
    R_ref = R_FLAT if R_ref is None else R_ref
    names = ("B0_pre", "B1_approach", "B2_pick", "B3_transfer", "B4_place",
             "B5_extra")
    return {
        "gate": {"mode": mode, "tol_xy_mm": 2.0, "tol_z_mm": 4.0,
                 "max_corr_mm": 60.0, "tol_yaw_deg": tol_yaw,
                 "max_corr_deg": 10.0, "rot_min_deg": 0.5,
                 "rot_propagate": rot_propagate, "rot_axis": rot_axis,
                 "ignore_y": ignore_y, "iterations": iterations,
                 "frames": 9, "settle_s": 0.0, "reanchor_max_mm": 50.0},
        "move": {"reanchor_min_mm": 0.5},
        "arms": {"armright": {
            "cam_role": "right", "bins": {"enabled": False},
            "align": {"enabled": True, "marker_size_mm": 37.4,
                      "marker": {"type": "qr", "id": 1, "data": ""},
                      "ref": {"p_base": list(REF_P), "p_cam": [0.0, 0.0, 0.41],
                              "yaw_cam_deg": 0.0, "yaw_base_deg": 0.0,
                              "R_marker_base": R_ref.tolist(),
                              "key": "qr:A-1-1", "created": "t"}},
            "actions": {n: {"title": n, "waypoints": [wp(-0.43, -0.18, 0.0)],
                            "speed": None, "vacuum": None,
                            "bins": {"split": 0, "tail": []}}
                        for n in names}}},
    }


class _RL:
    def __init__(self):
        self.events = []

    def event(self, *a, **kw):
        self.events.append((tuple(a), kw))

    def line(self, s):
        pass

    def of(self, kind):
        return [kw for a, kw in self.events if a and a[0] == kind]


class _Cams:
    def get(self, role):
        return object()


class Runner:
    def __init__(self, cfg):
        self.cfg = cfg
        self.robot = object()
        self.cameras = _Cams()
        self.finder = object()
        self.runlog = _RL()
        self.abort_event = threading.Event()
        self.arms = {}

    def _sleep_abort(self, s):
        pass

    def _step_gate(self, arm):
        pass

    def note(self, s):
        pass


def fake_plan(arm, q_deg, *, op, timeout=20.0, **params):
    if op == "fk":
        return {"ok": True, "pos_m": [float(v) for v in q_deg[:3]],
                "quat": [0.0, 0.0, 0.0, 1.0]}
    t = [float(v) for v in params["target_pos_m"]]
    return {"ok": True, "waypoints_deg": [[t[0], t[1], t[2], 0.0, 0.0, 0.0, 0.0]]}


flow.plan_cartesian_path = fake_plan
flow_store.load_handeye_T = lambda arm: np.eye(4)      # az=1,手眼=单位阵


def meas(d_mm=(0, 0, 0), rot_deg=0.0, axis=(0, 0, 1), R_ref=None,
         yaw_cam=0.0, yaw_base=0.0, parallax_mm=(0, 0, 0)):
    """一次假测量: 码位置 = 参考 + d;码姿态 = 参考 @ 绕 axis 转 rot_deg。"""
    R_ref = R_FLAT if R_ref is None else R_ref
    return {"p_base": [REF_P[i] + d_mm[i] / 1000.0 for i in range(3)],
            "p_cam": [v + parallax_mm[i] / 1000.0
                      for i, v in enumerate((0.0, 0.0, 0.41))],
            "yaw_cam_deg": yaw_cam, "yaw_base_deg": yaw_base,
            "R_marker_base": (axis_rot(axis, rot_deg) @ R_ref).tolist(),
            "z_cam_mm": 410.0, "frames_used": 9, "key": "qr:A-1-1",
            "spread_mm": [0.1, 0.1, 0.3], "corner_px": [[0, 0]] * 4}


def run_gate(cfg, measures):
    """按序喂测量,跑真实 align_gate。返回 (结果|异常, 提示行, runlog, loop)。"""
    seq = list(measures)
    flow.measure_marker_base = lambda *a, **k: seq.pop(0) if len(seq) > 1 \
        else seq[0]                        # 最后一帧测量之后保持不变
    rn = Runner(cfg)
    lo = flow.ArmLoop(rn, "armright")
    said = []
    lo.say = said.append
    lo.check_abort = lambda: None
    lo.end_pose = lambda: {"position": [0.0, 0.0, 0.4],
                           "orientation": [0.0, 0.0, 0.0, 1.0]}
    moves = []
    lo.move_delta = lambda corr, name="correct": moves.append(
        ("delta", name, [round(float(v) * 1000.0, 3) for v in corr]))
    lo.move_target = lambda pos, rpy, name="move", **kw: moves.append(
        ("target", name))
    try:
        res, err = lo.align_gate("align", where="裁剪取料位"), None
    except ValueError as e:
        res, err = None, e
    return res, err, said, rn.runlog, lo, moves


# ================= R1/R2 开关关: 码姿态读数不再致拒停 =================
BIG = [meas(rot_deg=20.0)]                 # 码没挪,姿态读数 20°(> 上限 10°)
res, err, said, rl, lo, _ = run_gate(mk_cfg(rot_propagate=True), BIG)
report("R1 开关开(原行为): 码姿态 20°>上限 → gate_fail[prop_rot_over_limit] 停线",
       res is None and err is not None and "拒绝传播旋转" in str(err)
       and [k["reason"] for k in rl.of("gate_fail")] == ["prop_rot_over_limit"])
res, err, said, rl, lo, _ = run_gate(mk_cfg(rot_propagate=False), BIG)
report("R2 开关关: 同样的 20° 读数 → T1 放行,不传播(无 dR 锁存)、不停线",
       isinstance(res, dict) and res.get("tier") == "T1"
       and lo._startup_meas_dR is None and not rl.of("gate_fail")
       and any("不传播码旋转" in s for s in said))

# ================= R3/R4 平移定标带不带旋转 =================
D = (5.0, 0.0, 3.0)                        # 实测码位移 5mm/3mm(超容差 → T2 修一次)


def two_steps(rot):
    return [meas(d_mm=D, rot_deg=rot), meas(d_mm=D, rot_deg=rot)]


for rot_prop in (False, True):
    res, err, said, rl, lo, moves = run_gate(mk_cfg(rot_propagate=rot_prop),
                                             two_steps(4.0))
    ok = isinstance(res, dict) and res.get("tier") == "T2" and err is None
    if ok:
        lo._latch_startup_delta()
        ap = lo._startup_applied
    has_rot = ok and ap["dR"] is not None and abs(ap["dtheta"] - 4.0) < 1e-6
    ok = ok and np.allclose(ap["off"], np.array(D) / 1000.0) \
        and len(lo._shifted_wps) == 6
    report(f"R{'3' if not rot_prop else '4'} 开关{'关' if not rot_prop else '开'}: "
           f"平移 Δ 照常定标(6 套路点重解),旋转{'不' if not rot_prop else ''}锁存",
           ok and has_rot == rot_prop,
           f"_startup_applied.dR={'有' if has_rot else '无'}")

# ================= R5 θ基座 显示与事件 =================
res, err, said, rl, lo, _ = run_gate(
    mk_cfg(rot_propagate=False, R_ref=R_VERT),
    [meas(R_ref=R_VERT, yaw_base=153.7)])       # 平放码(x 轴沿 Z): yaw 读数是噪声
_gm = rl.of("gate_measure")[0]
report("R5a 码x轴≈基座Z轴: θ基座 不再显示成读数(标'不适用'),事件 dyaw_base=None",
       res is not None and any("θ基座不适用" in s and "153.7" not in s
                               for s in said)
       and _gm["dyaw_base_deg"] is None and _gm["yaw_base_ok"] is False)
res, err, said, rl, lo, _ = run_gate(
    mk_cfg(rot_propagate=False), [meas(yaw_base=5.0)])   # 平放码: 可判读
report("R5b 码x轴沿基座X: θ基座 照常显示(+5.0°)",
       res is not None and any("θ基座=+5.0°" in s for s in said)
       and rl.of("gate_measure")[0]["dyaw_base_deg"] == 5.0)

# ================= R6 _yaw_base_ok 判据 =================
c4 = json.loads((REAL_FLOWS / "流水线4.json").read_text(encoding="utf-8"))
Rv = [np.array(c4["arms"][a]["align"]["ref"]["R_marker_base"], float)
      for a in ("armleft", "armright")]
report("R6 判据: 流水线4 两臂现有参考码(x 轴≈基座Z)→ 不可判读;x 轴沿基座X 的码 → 可;坏输入 → 按可处理",
       not flow._yaw_base_ok(Rv[0]) and not flow._yaw_base_ok(Rv[1])
       and flow._yaw_base_ok(R_FLAT) and flow._yaw_base_ok(None)
       and flow._yaw_base_ok([[1, 2], [3]]))

# ================= R7 画面角不收敛的停线提示不再误判 =================
res, err, said, rl, lo, moves = run_gate(
    mk_cfg(rot_propagate=False, R_ref=R_VERT, iterations=2),
    [meas(R_ref=R_VERT, yaw_cam=2.5, yaw_base=-3.3)])
msg = "" if err is None else str(err)
report("R7 码x轴≈基座Z轴·画面角不收敛: 提示'基座系码角无法判读',不再说'码真被转了'",
       res is None and "未收敛" in msg and "无法判读" in msg
       and "码真被转了" not in msg and "基座系码角正常" not in msg
       and [k["reason"] for k in rl.of("gate_fail")] == ["not_converged"])
res, err, said, rl, lo, moves = run_gate(
    mk_cfg(rot_propagate=False, iterations=2),        # 平放码: 基座系可判读
    [meas(yaw_cam=2.5, yaw_base=6.0)])
msg = "" if err is None else str(err)
report("R7b x轴沿基座X 的码·同场景: 基座系 +6.0° 可判读 → 仍判'码真被转了'(原分型保留)",
       res is None and "码真被转了" in msg)

# ================= R8 存储 / 就绪检查 =================
orig_active = flow_store.active_flow()
flow_store.set_active_flow(flow_store.create_flow("__rot_t8__"))
_ok = flow_store.DEFAULTS["gate"].get("rot_propagate") is True
_ok = _ok and flow_store.load_config()["gate"]["rot_propagate"] is True
_ok = _ok and flow_store.update_config(
    {"gate": {"rot_propagate": False}})["gate"]["rot_propagate"] is False
_s1 = hashlib.sha256(flow_store.active_path().read_bytes()).hexdigest()
_rej = None
try:
    flow_store.update_config({"gate": {"rot_propagate": "false"}})
except ValueError as e:
    _rej = str(e)
_s2 = hashlib.sha256(flow_store.active_path().read_bytes()).hexdigest()
report("R8a 存储: 默认开;false 可存可读;'false'字符串被拒且不落盘",
       _ok and _rej and _s1 == _s2, f"拒绝原因: {_rej}")


def rot_warn(prop):
    c = flow_store.load_config()
    c["gate"].update({"mode": "startup", "rot_propagate": prop})
    c["cutter"] = {"enabled": True, "sim": True}
    return [w for w in flow_store.readiness(c)["warnings"]
            if "不传播码旋转" in w]


flow_store.set_active_flow(orig_active)
flow_store.delete_flow("__rot_t8__")
report("R8b 就绪检查: startup+开关关才提示,开着不提示",
       bool(rot_warn(False)) and not rot_warn(True))

# ================= R9 🔍测试按钮(test_align_gate)的判定 =================
SCHEME = "__rot_t9__"


def write_scheme(prop):
    p = tmp / "flows" / f"{SCHEME}.json"
    p.write_text(json.dumps(mk_cfg(rot_propagate=prop), ensure_ascii=False),
                 encoding="utf-8")
    flow_store.set_active_flow(SCHEME)


class _Robot:
    def get_end_poses(self):
        return {"armright": {"position": [0.0, 0.0, 0.4],
                             "orientation": [0.0, 0.0, 0.0, 1.0]}}


flow.measure_marker_base = lambda *a, **k: meas(rot_deg=20.0)
out_on = flow.test_align_gate(_Robot(), _Cams(), object(), "armright", "align")
write_scheme(False)
out_off = flow.test_align_gate(_Robot(), _Cams(), object(), "armright", "align")
report("R9 🔍测试按钮: 开着=码姿态 20° 判 REFUSE(原行为);关着=不因码姿态判 REFUSE,注明不传播",
       "REFUSE" in out_on["verdict"] and "REFUSE" not in out_off["verdict"]
       and "不传播" in out_off["verdict"]
       and out_off["drot_deg"] is not None and out_on["drot_deg"] is not None,
       f"关: {out_off['verdict'][:60]}")

# ================= Y1/Y2 忽略 y(只校 x/z) =================
DY = (5.0, 3.0, 3.0)                      # 实测位移: x5 / y3 / z3 mm
for ign in (True, False):
    res, err, said, rl, lo, moves = run_gate(
        mk_cfg(rot_propagate=False, ignore_y=ign),
        [meas(d_mm=DY), meas(d_mm=DY)])
    lo._latch_startup_delta()
    corr0 = next(m[2] for m in moves if m[1] == "align_fix0")
    want = [5.0, 0.0 if ign else 3.0, 3.0]
    report(f"Y1 忽略y={'开' if ign else '关'}: 首步修正量与定标 Δ 的 y 分量 = "
           f"{0.0 if ign else '实测值'}(x/z 原样)",
           err is None and np.allclose(corr0, want)
           and np.allclose(np.array(lo._startup_applied["off"]) * 1000.0, want)
           and (("实测 y +3.0mm 已忽略" in " ".join(said)) == ign))

# 复现 12-01 的现象: 大修正之后,深度方向(基座 y)的视差读数每步 ±4mm 跳。
# 替身里相机系=基座系,所以深度噪声喂在相机 y 上(实机光轴≈基座 +Y 同理)。
DEEP = [meas(d_mm=DY)] + [meas(d_mm=DY, parallax_mm=(0, 4.0 * s, 0))
                          for s in (1.0, -1.05, 0.975, -1.0, 1.025)]
res, err, said, rl, lo, moves = run_gate(
    mk_cfg(rot_propagate=False, ignore_y=True, iterations=5), DEEP)
n_ign = sum(1 for m in moves if m[1].startswith("align_fix"))
_gr = rl.of("gate_result")
report("Y2a 忽略y=开: 深度噪声 ±4mm 不参与判据 → 首步大修正后复测即收敛(只修 1 次)",
       err is None and len(_gr) == 1 and _gr[0]["tier"] == "T2" and n_ign == 1
       and _gr[0].get("ignored_y_mm") is not None
       and abs(_gr[0]["ignored_y_mm"]) > 3.0
       and any("视差(不含y)" in s for s in said))
res, err, said, rl, lo, moves = run_gate(
    mk_cfg(rot_propagate=False, ignore_y=False, iterations=5), DEEP)
n_chs = sum(1 for m in moves if m[1].startswith("align_fix"))
report("Y2b 忽略y=关(原行为): 同样的读数 → 追着深度噪声修满 5 次仍不收敛停线",
       res is None and err is not None and n_chs == 5
       and [k["reason"] for k in rl.of("gate_fail")] == ["not_converged"])
res, err, said, rl, lo, moves = run_gate(
    mk_cfg(rot_propagate=False, ignore_y=True, mode="verify", iterations=5),
    DEEP)
n_ver = sum(1 for m in moves if m[1].startswith("align_fix"))
report("Y2c 忽略y 只对 startup 模式生效: verify 模式下照旧追深度(不收敛)",
       res is None and err is not None and n_ver == 5)

# ================= Y3 传播旋转轴只留 Ry =================
NORM = (0.0, -1.0, 0.0)                   # 码法线≈基座 -Y: 绕它转=码在自身平面内歪
DX = (5.0, 0.0, 0.0)                      # 带一点平移,定标才不会走死区提前返回
cases = [
    ("绕X 20°(倾斜噪声,任意轴下会拒停)", dict(rot_deg=20.0, axis=(1, 0, 0)),
     "no_rot"),
    ("绕Y 4°(码在平面内歪)", dict(rot_deg=4.0, axis=NORM), "rot", 4.0),
    ("斜轴6.8° 轴[0.97,0.2,-0.14](12-01 13:16 实测)",
     dict(rot_deg=6.8, axis=(0.97, 0.2, -0.14)), "rot", 1.36),
    ("绕Y 20°(超上限)", dict(rot_deg=20.0, axis=NORM), "reject"),
]
for title, kw, want, *ang in cases:
    one = meas(d_mm=DX, **kw)
    res, err, said, rl, lo, moves = run_gate(
        mk_cfg(rot_propagate=True, rot_axis="y"), [one, one])
    ok = True
    info = ""
    if want == "reject":
        ok = res is None and err is not None and "拒绝传播旋转" in str(err)
    else:
        ok = isinstance(res, dict) and err is None
        if ok:
            lo._latch_startup_delta()
            ap = lo._startup_applied or {}
            dRa = ap.get("dR")
            if want == "no_rot":
                ok = ap.get("off") is not None and dRa is None
                info = "不停线、不传播旋转(平移照常定标)"
            else:
                a_u, ax_u = flow._rot_angle_axis(dRa) if dRa is not None \
                    else (None, None)
                ok = (dRa is not None and abs(a_u - ang[0]) < 0.02
                      and abs(abs(ax_u[1]) - 1.0) < 1e-6
                      and abs(ax_u[0]) < 1e-9 and abs(ax_u[2]) < 1e-9)
                info = f"锁存 {a_u:.2f}° 绕 {np.round(ax_u, 2).tolist()}"
    report(f"Y3 只留Ry · {title} → {'拒停' if want == 'reject' else info}", ok)

# 同样的"绕X 20°"在任意轴(原行为)下必须拒停 —— 证明是 rot_axis 在起作用
res, err, said, rl, lo, moves = run_gate(
    mk_cfg(rot_propagate=True, rot_axis="any"), [meas(rot_deg=20.0, axis=(1, 0, 0))])
report("Y3b 对照: 任意轴模式下绕X 20° 仍拒停(原行为未变)",
       res is None and err is not None and "拒绝传播旋转" in str(err))

# ================= Y4 _restrict_rot_axis 单元 =================
rng = np.random.default_rng(1201)
_w = 0.0
for _ in range(200):
    a = rng.normal(size=3)
    a /= np.linalg.norm(a)
    R = axis_rot(a, rng.uniform(-60, 60))
    ang, ax = flow._rot_angle_axis(R)
    Rz, angz, axz = flow._restrict_rot_axis(R, "z")
    ang2, ax2 = flow._rot_angle_axis(Rz)
    _w = max(_w, abs(ang2 - abs(ang * ax[2])),
             float(np.linalg.norm(ax2 * np.sign(ang * ax[2]) - np.array([0, 0, 1.0]))))
same = flow._restrict_rot_axis(R, "any")[0] is R
Ry = axis_rot((0, 1, 0), 7.0)
pure = np.allclose(flow._restrict_rot_axis(Ry, "y")[0], Ry)
report("Y4 轴限定: 只留绕Z分量=旋转向量在Z上的投影(200 组随机);任意轴原样;纯Ry 不变",
       _w < 1e-6 and same and pure, f"最大偏差 {_w:.1e}")

# ================= Y5 存储 / 就绪检查 =================
orig_active = flow_store.active_flow()
flow_store.set_active_flow(flow_store.create_flow("__rot_y5__"))
_ok = flow_store.DEFAULTS["gate"].get("ignore_y") is False \
    and flow_store.DEFAULTS["gate"].get("rot_axis") == "any"
_ok = _ok and flow_store.load_config()["gate"]["ignore_y"] is False
out = flow_store.update_config({"gate": {"ignore_y": True, "rot_axis": "Y"}})
_ok = _ok and out["gate"]["ignore_y"] is True and out["gate"]["rot_axis"] == "y"
flow_store.update_config({"gate": {"mode": "startup"}})
_ok = _ok and flow_store.load_config()["gate"]["ignore_y"] is True
_rej = []
for bad in ({"ignore_y": "false"}, {"rot_axis": "q"}, {"rot_axis": 5}):
    try:
        flow_store.update_config({"gate": bad})
        _rej.append(None)
    except ValueError as e:
        _rej.append(str(e))
report("Y5a 存储: 默认 关/any;可存可读('Y'归一成'y');非法值被拒",
       _ok and all(_rej), f"{_rej}")


def y_warn(ign, axis):
    c = flow_store.load_config()
    c["gate"].update({"mode": "startup", "ignore_y": ign, "rot_axis": axis,
                      "rot_propagate": True})
    c["cutter"] = {"enabled": True, "sim": True}
    w = flow_store.readiness(c)["warnings"]
    return (any("忽略 y 位移" in x for x in w),
            any("只留绕基座" in x for x in w))


flow_store.set_active_flow(orig_active)
flow_store.delete_flow("__rot_y5__")
report("Y5b 就绪检查: 忽略y/轴限定 各自开了才提示",
       y_warn(False, "any") == (False, False)
       and y_warn(True, "any") == (True, False)
       and y_warn(False, "y") == (False, True)
       and y_warn(True, "y") == (True, True))

# ================= Y6 🔍测试按钮的判定同口径 =================
_c = mk_cfg(rot_propagate=True, rot_axis="y", ignore_y=True)
_c["arms"]["armright"]["align"]["ref"]["p_base"] = [0.0, 0.297, 0.0]   # 实测 y 偏 3mm
(tmp / "flows" / f"{SCHEME}.json").write_text(
    json.dumps(_c, ensure_ascii=False), encoding="utf-8")
flow.measure_marker_base = lambda *a, **k: meas(rot_deg=20.0, axis=(1, 0, 0))
_out = flow.test_align_gate(_Robot(), _Cams(), object(), "armright", "align")
report("Y6 🔍测试按钮: 忽略y 时 y +3mm 不影响 PASS;只留Ry 时绕X 20° 不判 REFUSE",
       "PASS" in _out["verdict"] and "REFUSE" not in _out["verdict"]
       and _out["ignore_y"] is True and _out["rot_axis"] == "y"
       and _out["dyaw_cam_deg"] is not None and "已忽略" in _out["verdict"],
       _out["verdict"][:70])

# ================= 收尾 =================
flow_store.FLOWS_DIR, flow_store.ACTIVE_MARK_PATH = REAL_FLOWS, REAL_ACTIVE
same = real_active_sha() == sha_before_all
shutil.rmtree(tmp, ignore_errors=True)
report("R10 测试全程未改动真实激活方案文件", same)
n_fail = sum(1 for _, ok in RESULTS if not ok)
print(f"\n==== {len(RESULTS) - n_fail}/{len(RESULTS)} 通过 ====")
sys.exit(1 if n_fail else 0)
