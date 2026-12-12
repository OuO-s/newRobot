#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""袋心取点方式 aim_mode(2026-12-12)离线回归。

背景: 旧取点 = 框内"最近深度圈"的 3D 质心。充气袋顶面是鼓的/歪的,哪边高
质心就偏哪边(实拍 L1-6 只有 62% 像素入带,袋心比正下方那层靠机械臂 17mm,
流水线下面行吸取整体"往下")。用户口径: 平面位置用画出来的检测框中心更准
(袋子会倾斜但一般不大),深度只用来定高度。

不连相机/机器人: 用假深度会话(内参 fx=fy=500, 主点 320,240)。
用法: /usr/bin/python3 -I tests/test_aim_bbox.py"""
import copy
import site
import sys
from pathlib import Path

sys.path.append(site.getusersitepackages())
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import numpy as np                              # noqa: E402

import pick_flow as pf                          # noqa: E402
import pick_store                               # noqa: E402

FAILS = []


def check(name, ok, info=""):
    print(f"[{'PASS' if ok else 'FAIL'}] {name}  {info}")
    if not ok:
        FAILS.append(name)


PPX, PPY, F = 320.0, 240.0, 500.0


def cam(px, py, z):
    """像素 + 深度(m) → 相机系点(与 DepthSession.pixel_at_depth 同式,像素取整)。"""
    u, v = int(round(px)), int(round(py))
    return np.array([(u - PPX) * z / F, (v - PPY) * z / F, z])


class Sess:
    """假深度会话: box_face_points 按构造给; pixel_to_3d 在指定像素返回
    指定深度(模拟框中心处的实测深度),其它像素返回 None。"""

    def __init__(self, face=None, center_depth=None, centroid_depth=None):
        self.face = face                      # dict 或 None
        self.center_depth = center_depth      # 框中心实测深度(m) 或 None
        self.centroid_depth = centroid_depth
        self.calls = []

    def box_face_points(self, box):
        self.calls.append(("face", tuple(box)))
        return self.face

    def pixel_to_3d(self, u, v, radius=14):
        self.calls.append(("p3d", round(u, 1), round(v, 1), radius))
        if radius == pf.BBOX_Z_RADIUS and self.center_depth is not None:
            return cam(u, v, self.center_depth)
        if radius == 14 and self.centroid_depth is not None:
            return cam(u, v, self.centroid_depth)
        return None

    def pixel_at_depth(self, u, v, z_m):
        self.calls.append(("pad", round(u, 1), round(v, 1), round(z_m, 4)))
        return cam(u, v, z_m)

    def box_depth_3d(self, box):
        return None


def det(box, cen=(300.0, 250.0)):
    return {"cls": "front", "conf": 0.9, "box": list(box), "centroid": list(cen),
            "action": "ok", "head_dev_deg": 0.0, "head_up": True}


FACE = {"p_cam": np.array([0.02, 0.03, 0.46]),   # 深度质心: 被"鼓包"带偏 20mm
        "z_mm": 460.0, "n_pts": 400, "frac": 0.62}
BOX = [270.0, 200.0, 370.0, 300.0]               # 框中心 (320, 250)
UC, VC = (BOX[0] + BOX[2]) / 2.0, (BOX[1] + BOX[3]) / 2.0


def run(d, sess, mode="bbox"):
    rows, rej = pf.bag_points([d], np.eye(4), np.eye(4), sess,
                              ghost_min_z_mm=200.0, aim_mode=mode)
    return rows, rej


def t_bbox():
    # (1) 默认: 平面位置 = 框中心像素, 深度 = 中心处实测深度
    s = Sess(face=FACE, center_depth=0.455)
    rows, rej = run(det(BOX), s)
    want = cam(UC, VC, 0.455)
    check("bbox: 袋心 = 框中心像素 + 中心实测深度",
          len(rows) == 1 and np.allclose(rows[0]["p_base"], want, atol=1e-6)
          and rows[0]["aim"] == "bbox_center" and rows[0]["z_mm"] == 455.0,
          f"{rows and rows[0]['p_base']} aim={rows and rows[0]['aim']}")
    check("bbox: 与旧'深度质心'的差 = 鼓包造成的偏移(这里 x 差 20mm)",
          rows and abs((FACE["p_cam"][0] - rows[0]["p_base"][0]) * 1000 - 20) < 0.6)
    check("bbox: 深度仍取自框内最近深度面(先调 box_face_points)",
          s.calls[0][0] == "face")
    check("bbox: 行里记录中心深度与面深度的差", rows and rows[0].get("aim_dz_mm") == -5.0,
          str(rows and rows[0].get("aim_dz_mm")))

    # (2) 中心处深度不可用(反光空洞) → 用袋顶面平均深度, 平面位置仍是框中心
    s = Sess(face=FACE, center_depth=None)
    rows, rej = run(det(BOX), s)
    check("bbox: 中心深度无效 → 框中心 + 袋顶面深度",
          len(rows) == 1 and rows[0]["aim"] == "bbox_center_facez"
          and np.allclose(rows[0]["p_base"], cam(UC, VC, 0.460), atol=1e-6),
          f"{rows and rows[0]['p_base']}")

    # (3) 中心处深度深得不像本袋(落在下层袋上, > 面深度+40mm) → 不信,用面深度
    s = Sess(face=FACE, center_depth=0.460 + 0.050)
    rows, rej = run(det(BOX), s)
    check("bbox: 中心深度落在下层(面+50mm) → 弃用,用袋顶面深度",
          len(rows) == 1 and rows[0]["aim"] == "bbox_center_facez"
          and abs(rows[0]["z_mm"] - 460.0) < 1e-6, str(rows and rows[0]["z_mm"]))

    # (4) 中心处深度在可信带下沿(面+40mm, 歪斜袋的中心) → 照用
    s = Sess(face=FACE, center_depth=0.460 + 0.038)
    rows, rej = run(det(BOX), s)
    check("bbox: 中心比面深 38mm(歪斜袋中心) → 仍用实测深度",
          len(rows) == 1 and rows[0]["aim"] == "bbox_center"
          and abs(rows[0]["z_mm"] - 498.0) < 1e-6, str(rows and rows[0]["z_mm"]))

    # (5) 旧方式可切回: 结果与旧的深度质心逐位一致
    s = Sess(face=FACE, center_depth=0.455)
    rows, rej = run(det(BOX), s, mode="face3d")
    check("face3d: 切回旧方式 → 仍是深度质心",
          len(rows) == 1 and rows[0]["aim"] == "face3d"
          and np.allclose(rows[0]["p_base"], FACE["p_cam"], atol=1e-6)
          and rows[0]["face_frac"] == 0.62)

    # (6) 深度面拿不到(遮挡/覆盖不足) → 旧兜底链不变(关键点质心圆中值)
    s = Sess(face=None, centroid_depth=0.47)
    rows, rej = run(det(BOX), s)
    check("无深度面 → 退关键点质心圆中值(兜底链不变)",
          len(rows) == 1 and np.allclose(rows[0]["p_base"], cam(300, 250, 0.47), atol=1e-6)
          and "face_frac" not in rows[0] and rows[0].get("aim") is None)

    # (7) 鬼影拒收照旧
    s = Sess(face={"p_cam": np.array([0.0, 0.0, 0.15]), "z_mm": 150.0,
                   "n_pts": 400, "frac": 1.0}, center_depth=0.15)
    rows, rej = run(det(BOX), s)
    check("鬼影(近距) → 拒收", not rows and len(rej) == 1
          and "鬼影" in rej[0]["reason"], str(rej))

    # (8) 检测框缺角(旧数据) → 不走框中心,用深度质心
    s = Sess(face=FACE, center_depth=0.455)
    d = det(BOX); d["box"] = [270.0, 200.0, 370.0]
    rows, rej = run(d, s)
    check("检测框不完整 → 退深度质心", len(rows) == 1 and rows[0]["aim"] == "face3d")


def t_config():
    check("配置: 默认 bbox", pick_store.DEFAULTS.get("aim_mode") == "bbox")
    cfg = pick_store.load_config()
    check("配置: 现场没设过 → 读出来也是 bbox", cfg.get("aim_mode") == "bbox")
    try:
        pick_store.update_config({"aim_mode": "xxx"})
        check("配置: 非法值被拒", False)
    except ValueError as e:
        check("配置: 非法值被拒", "aim_mode" in str(e))


def t_scan_once_passes_mode():
    """scan_once 把配置里的 aim_mode 传给 bag_points(流水线和吸取页都走它)。"""
    import time as _t
    seen = []

    def fake_bp(dets, T1, T2, sess, **kw):
        seen.append(kw)
        return [{"index": 1, "order": 1, "layer": 1, "slot": 1, "label": "L1-1", "cls": "front",
                 "conf": 0.9, "z_mm": 460.0, "p_base": [0.0, -0.15, 0.5]}], []
    orig = (pf.bag_points, pf.detect_via_pose_service, pf.order_bags,
            pick_store.load_handeye_T, pick_store.save_last_scan)
    pf.bag_points = fake_bp
    pf.detect_via_pose_service = lambda *a, **k: {"detections": [det(BOX)]}
    pf.order_bags = lambda rows, *a, **k: rows
    pick_store.load_handeye_T = lambda: np.eye(4)
    pick_store.save_last_scan = lambda p: None

    class Prov:
        def start_session(self, role):
            pass

        session = None

    class Grab:
        def grab_pair(self, timeout_s=10.0):
            return {"color": np.zeros((480, 640, 3), np.uint8), "synced": True}

    class Robot:
        def get_end_poses(self):
            return {"armleft": {"position": [0.1, 0.3, 0.6],
                               "orientation": [0.0, 0.0, 0.0, 1.0]}}

    try:
        Prov.session = Grab()
        for mode in ("bbox", "face3d"):
            seen.clear()
            pf.scan_once(Robot(), Prov(), {"ghost_min_z_mm": 200.0, "cam_role": "left",
                                           "conf": 0.5, "layer_mm": 25.0,
                                           "aim_mode": mode}, replay=False)
            check(f"scan_once: 配置 aim_mode={mode} 传到 bag_points",
                  seen and seen[0].get("aim_mode") == mode, str(seen))
        seen.clear()
        pf.scan_once(Robot(), Prov(), {"ghost_min_z_mm": 200.0, "cam_role": "left",
                                       "conf": 0.5, "layer_mm": 25.0}, replay=False)
        check("scan_once: 配置里没有 aim_mode(旧配置文件) → 默认 bbox",
              seen and seen[0].get("aim_mode") == "bbox", str(seen))
    finally:
        (pf.bag_points, pf.detect_via_pose_service, pf.order_bags,
         pick_store.load_handeye_T, pick_store.save_last_scan) = orig


def t_real_shape():
    """用今天的实拍数复核判断本身: 旧取点(深度质心)在鼓包袋上的偏移方向。

    12-12 11:44 流水线扫描: L1-6 深度入带比例 0.62,袋心 x=152.2;它正下方
    第二层 L2-6 袋心 x≈134.7(平整袋,入带比例高)。上、下两层是摆在一起
    的,真实位置不会差近 20mm —— 差的那截就是鼓包把质心拉向机械臂。"""
    l16_face, l26 = 152.2, 134.7
    l18_face, l28 = 115.1, 116.0          # 入带比例 1.0 的平整袋
    check("实拍复核: 鼓包袋(L1-6, 入带 62%) 质心比下层靠机械臂 ~17mm",
          12.0 < (l16_face - l26) < 22.0, f"{l16_face - l26:+.1f}mm")
    check("实拍复核: 平整袋(L1-8, 入带 100%) 与下层对齐(±3mm)",
          abs(l18_face - l28) < 3.0, f"{l18_face - l28:+.1f}mm")


def main():
    t_bbox()
    t_config()
    t_scan_once_passes_mode()
    t_real_shape()
    print()
    if FAILS:
        print(f"FAILED {len(FAILS)}: {FAILS}")
        sys.exit(1)
    print("ALL PASS")


if __name__ == "__main__":
    main()
