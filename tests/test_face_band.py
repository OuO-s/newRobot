#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""袋心取点: 深度带不对称回归(2026-12-12)。

背景: box_face_points 原先只取"最近深度峰 ±12mm"的像素算袋心。充气袋
顶面是鼓的、歪的 —— 哪边高就只有哪边入选,质心被拉向高的一侧。整箱实测
L1-6(靠机械臂那侧高)入选占比 0.62,袋心比真实中心靠机械臂 20.4mm,
吸嘴落在袋子靠机械臂那半边;顶面平的袋(占比 1.0)只偏 ~5mm。
修: 峰以上 12mm、峰以下 35mm —— 袋自己的顶面整面入选;上一层/下一层
袋顶面相距 ≈48mm,收不进下一层。

用合成深度图(不连相机):
  平顶 → 结果与旧算法逐位一致;歪顶 → 质心回到面中心;下层露出部分 → 不混入;
  框内有效深度像素不足 → 仍返回 None;帧过期 → None。
用法: /usr/bin/python3 -I tests/test_face_band.py"""
import site
import sys
import threading
import time
from pathlib import Path

sys.path.append(site.getusersitepackages())
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

import numpy as np                                  # noqa: E402

from depth_provider import DepthSession             # noqa: E402

FAILS = []
W, H = 640, 480
INTR = {"fx": 606.5, "fy": 603.1, "ppx": 317.6, "ppy": 248.3}


def check(name, cond, detail=""):
    print(("PASS " if cond else "FAIL ") + name
          + (f"  [{detail}]" if detail and not cond else ""))
    if not cond:
        FAILS.append(name)


def mk_session(depth):
    s = object.__new__(DepthSession)
    s._lock = threading.Lock()
    s._depth = depth.astype(np.uint16)
    s._intr = dict(INTR)
    s._depth_ts = time.time()
    return s


def box(x1, y1, x2, y2):
    return [x1, y1, x2, y2]


def face(depth_img, x1, y1, x2, y2, fn, bg=0):
    """在 (x1,y1)-(x2,y2) 内按 fn(u, v) 写深度(mm);框外 bg。"""
    d = np.full((H, W), float(bg))
    us, vs = np.meshgrid(np.arange(x1, x2), np.arange(y1, y2))
    d[y1:y2, x1:x2] = fn(us, vs)
    return d


def old_way(sess, b):
    """旧算法 = 上下都 12mm(用同一个函数把向下带宽设回 12)。"""
    return sess.box_face_points(b, tol_down_mm=12.0)


def center_px(out):
    """把 p_cam 投回像素,便于和框中心比。"""
    x, y, z = out["p_cam"]
    return (x / z * INTR["fx"] + INTR["ppx"], y / z * INTR["fy"] + INTR["ppy"])


def main():
    # 检测框 100x200(近行一整只袋);函数内部先内缩 12% 再取像素
    x1, y1, x2, y2 = 270, 270, 370, 470
    bx, by = (x2 - x1) * 0.12, (y2 - y1) * 0.12
    sx1, sy1, sx2, sy2 = (round(x1 + bx), round(y1 + by), round(x2 - bx), round(y2 - by))
    cx, cy = (sx1 + sx2) / 2.0 + 0.5, (sy1 + sy2) / 2.0 + 0.5     # 像素中心
    print(f"检测框 {x1},{y1},{x2},{y2} → 内缩后有效区 {sx1},{sy1},{sx2},{sy2}, 中心 ({cx},{cy})")
    TILT = 35.0          # 袋顶面整个倾斜量(mm): 画面下方(靠机械臂)高

    # (a) 平顶: 与旧算法逐位一致
    flat = face(None, 0, 0, W, H, lambda u, v: 450.0)
    s = mk_session(flat)
    new, old = s.box_face_points(box(x1, y1, x2, y2)), old_way(s, box(x1, y1, x2, y2))
    check("平顶: 新旧质心逐位一致", np.allclose(new["p_cam"], old["p_cam"], atol=1e-12)
          and new["n_pts"] == old["n_pts"], f"{new['p_cam']} vs {old['p_cam']}")
    px = center_px(new)
    check("平顶: 质心在框中心", abs(px[0] - cx) < 1.5 and abs(px[1] - cy) < 1.5, str(px))
    check("平顶: 深度 = 面深度", abs(new["z_mm"] - 450.0) < 0.5, str(new["z_mm"]))

    # (b) 歪顶: 靠机械臂一侧(画面下方)高,整个面倾斜 TILT
    tilt = face(None, 0, 0, W, H,
                lambda u, v: 450.0 - (v - y1) / (y2 - y1) * TILT)
    s = mk_session(tilt)
    new, old = s.box_face_points(box(x1, y1, x2, y2)), old_way(s, box(x1, y1, x2, y2))
    pn, po = center_px(new), center_px(old)
    check(f"歪顶(下方高 {TILT:.0f}mm): 旧算法质心被拉向高侧 ≥15px",
          (po[1] - cy) >= 15.0, str(po))
    check("歪顶: 新算法质心回到面中心(≤1.5px)", abs(pn[0] - cx) < 1.5 and abs(pn[1] - cy) < 1.5, str(pn))
    check("歪顶: 新算法把整面都收进来(占比≈1)", new["frac"] > 0.97, str(new["frac"]))
    check("歪顶: 取点深度 = 整面平均", abs(new["z_mm"] - (450.0 - TILT / 2)) < 1.0, str(new["z_mm"]))
    check("歪顶: 旧算法只收到约六成像素(与实测 L1-6 的 0.62 同量级)",
          0.45 <= old["frac"] <= 0.75, str(old["frac"]))

    # (c) 反向歪(画面上方高)同样回到中心,且旧算法是往反方向偏
    tilt2 = face(None, 0, 0, W, H,
                 lambda u, v: 450.0 - (y2 - v) / (y2 - y1) * TILT)
    s = mk_session(tilt2)
    new, old = s.box_face_points(box(x1, y1, x2, y2)), old_way(s, box(x1, y1, x2, y2))
    pn, po = center_px(new), center_px(old)
    check(f"歪顶(上方高 {TILT:.0f}mm): 质心回到面中心", abs(pn[0] - cx) < 1.5 and abs(pn[1] - cy) < 1.5, str(pn))
    check("歪顶(上方高): 旧算法往反方向偏 ≥15px", (cy - po[1]) >= 15.0, str(po))

    # (d) 下一层袋从框的下沿露进来(低 48mm,占框下部 30%): 不能混入
    def two_layer(u, v):
        return np.where(v < y2 - 0.30 * (y2 - y1), 450.0, 498.0)
    s = mk_session(face(None, 0, 0, W, H, two_layer))
    new = s.box_face_points(box(x1, y1, x2, y2))
    pn = center_px(new)
    split_v = y2 - 0.30 * (y2 - y1)                  # 上/下层分界行
    top_cy = (sy1 + split_v) / 2.0 + 0.5             # 有效区里"上层那块"的中心
    check("下层露出(低 48mm): 不混入 —— 质心在上层那块的中心、深度≈450",
          abs(pn[1] - top_cy) < 2.0 and abs(new["z_mm"] - 450.0) < 1.0, f"{pn} z={new['z_mm']}")

    # (e) 下层露出 + 上层歪: 仍是上层整面的中心
    def two_layer_tilt(u, v):
        return np.where(v < y2 - 0.30 * (y2 - y1),
                        440.0 + (v - y1) / (y2 - y1) * -20.0, 498.0)
    s = mk_session(face(None, 0, 0, W, H, two_layer_tilt))
    new = s.box_face_points(box(x1, y1, x2, y2))
    pn = center_px(new)
    check("下层露出+上层歪: 质心仍在上层整面中心", abs(pn[1] - top_cy) < 2.0, str(pn))

    # (f) 框内有效深度像素不足 40 个(深度大面积无效/出视野) → 返回 None
    #     (注: 函数里的"占比"是相对**有效像素**算的;有效像素太少走的是这条 <40 判断)
    hole = face(None, 0, 0, W, H,
                lambda u, v: np.where(((v - y1) < 6) & ((u - x1) < 5), 450.0, 0.0))
    s = mk_session(hole)
    check("有效深度像素不足 40 个: 返回 None", s.box_face_points(box(x1, y1, x2, y2)) is None)

    # (g) 深度过期 → None
    s = mk_session(flat)
    s._depth_ts = time.time() - 10
    check("深度帧过期: 返回 None", s.box_face_points(box(x1, y1, x2, y2)) is None)

    print()
    if FAILS:
        print(f"FAILED {len(FAILS)}: {FAILS}")
        sys.exit(1)
    print("ALL PASS")


if __name__ == "__main__":
    main()
