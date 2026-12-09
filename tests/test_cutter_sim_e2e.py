#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""裁剪流水线编排 · SIM 端到端(2026-12-09 暂停/恢复机制改造后的整线冒烟)。

用**真实的**流水线3 方案(克隆到临时目录,cutter.sim=True)、真实 FlowRunner /
ArmLoop 编排、SimArmLoop(臂/相机原语按耗时占位)、机构 SIM —— 与网页「✂ 裁剪机构
测试」按钮同一入口: FlowRunner.start(None, only="cutter", rounds=1)。
不碰机器人/相机/Jetson/阀,也不写用户的 logs/flow、flow_data(全在临时目录)。

  E1 正常跑完 1 轮: 零挂起、零警报、FILLED 置位、轮次 1
  E2 跑到一半升降出故障(CutterError): 流水线挂起 + 警报 → 放行后接着跑完,
     不停线、轮次不丢(改造前这里是异常停线)
较慢(每轮 ≈ 1 分钟,占位按真实节拍睡)。运行: /usr/bin/python3 tests/test_cutter_sim_e2e.py"""
import json
import sys
import tempfile
import time
import traceback
from pathlib import Path

WEB = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(WEB))

import alert_center                     # noqa: E402
import flow                             # noqa: E402
import flow_runlog                      # noqa: E402
import flow_store                       # noqa: E402

FAILS = []


def check(name, cond, detail=""):
    print(("PASS " if cond else "FAIL ") + name
          + (f"  [{str(detail)[:500]}]" if detail and not cond else ""), flush=True)
    if not cond:
        FAILS.append(name)


def run_once(label, *, inject=None, wait_s=300):
    """跑一次裁剪机构测试(1 轮)。inject(runner) 在线程起来后注入故障。
    返回 {rn, holds, dur}。"""
    tmp = Path(tempfile.mkdtemp(prefix="e2e_"))
    saved = (flow_store.FLOWS_DIR, flow_store.ACTIVE_MARK_PATH,
             flow_runlog.LOG_ROOT)
    src = saved[0] / "流水线3.json"
    if not src.is_file():
        print(f"SKIP {label}: 没有流水线3 方案")
        return None
    rn = None
    try:
        (tmp / "flows").mkdir()
        (tmp / "logs").mkdir()
        cfg = json.loads(src.read_text(encoding="utf-8"))
        cfg["cutter"]["sim"] = True                     # 机构只占位,不连 Jetson
        (tmp / "flows" / "流水线3.json").write_text(
            json.dumps(cfg, ensure_ascii=False), encoding="utf-8")
        (tmp / "flow_active.json").write_text('{"name": "流水线3"}',
                                              encoding="utf-8")
        flow_store.FLOWS_DIR = tmp / "flows"
        flow_store.ACTIVE_MARK_PATH = tmp / "flow_active.json"
        flow_runlog.LOG_ROOT = tmp / "logs"
        rn = flow.FlowRunner()
        rn.alert_center = alert_center.AlertCenter(
            config_path=tmp / "alerts.json")
        rn.alert_center.register_resumer("flow", rn._resume_from_alert)
        t0 = time.time()
        out = rn.start(None, only="cutter", rounds=1)
        check(f"{label}: 启动成功(臂占位 + 机构 SIM)", out is not None
              and rn.arm_sim and rn.cutter is not None and rn.cutter.sim,
              str(out)[:200])
        if inject is not None:
            inject(rn)
        holds = []
        while rn.running and time.time() - t0 < wait_s:
            h = rn.manual_check_hold()
            if h is not None and (not holds
                                  or holds[-1]["signal_id"] != h["signal_id"]):
                time.sleep(0.5)                  # 等相位/日志写完
                h = rn.manual_check_hold()
                holds.append(dict(h))
                print(f"   … 挂起: {h.get('title')} (action={h.get('action')},"
                      f" 已等 {h.get('waited_s')}s) → 放行", flush=True)
                print("     确认框文案:", (h.get("fix") or "")[:160], flush=True)
                rn.resume_manual_check(note="e2e 自动放行")
            time.sleep(0.2)
        if rn.running:
            rn.stop()
            check(f"{label}: 在 {wait_s}s 内跑完", False, "超时,已软停")
        return {"rn": rn, "holds": holds, "dur": round(time.time() - t0, 1),
                "tmp": tmp}
    except Exception:                                   # noqa: BLE001
        traceback.print_exc()
        check(f"{label}: 不抛异常", False, "见上面的堆栈")
        if rn is not None and rn.running:
            rn.stop()
        return {"rn": rn, "holds": [], "dur": 0, "tmp": tmp}
    finally:
        (flow_store.FLOWS_DIR, flow_store.ACTIVE_MARK_PATH,
         flow_runlog.LOG_ROOT) = saved


def t_normal():
    r = run_once("E1 正常")
    if r is None:
        return
    rn = r["rn"]
    check("E1: 零挂起、零警报(改造不碰正常编排)", r["holds"] == []
          and rn.alert_center.active() == []
          and rn.alert_center.snapshot()["history"] == [], str(r["holds"]))
    check("E1: 跑满 1 轮正常收尾(没有异常停线)",
          rn._failed is None and not rn.abort_event.is_set()
          and (rn._rounds_brief() or {}).get("done") == 1,
          f"failed={rn._failed} rounds={rn._rounds_brief()}")
    left = rn.arms.get("armleft")
    kinds = [s["step"] for s in rn._cut_steps]
    check("E1: 机构步序列 回零→中间→推①→推②,全部成功",
          kinds == ["lift_home", "lift_mid", "push1", "push2"]
          and all(s["ok"] for s in rn._cut_steps), str(rn._cut_steps))
    check("E1: 左臂循环 1 次完成", left is not None and left.cycles == 1
          and left.error is None, f"cycles={getattr(left, 'cycles', None)} "
          f"err={getattr(left, 'error', None)}")
    print(f"   (E1 用时 {r['dur']}s)")


def t_fault():
    def inject(rn):
        orig = rn.cutter.lift_middle

        def broken(abort_cb=None):
            rn.cutter.lift_middle = orig          # 只坏这一次
            raise flow.CutterError("升降↓11圈→中间点: e2e 模拟超时 60s")
        rn.cutter.lift_middle = broken
    r = run_once("E2 升降故障", inject=inject)
    if r is None:
        return
    rn, holds = r["rn"], r["holds"]
    check("E2: 升降出故障 → 流水线挂起 1 次(不停线),标题点明『升降→中间点』",
          len(holds) == 1 and "升降→中间点" in (holds[0].get("title") or "")
          and holds[0].get("code") == "cutter_fault"
          and holds[0].get("action") == "continue", str(holds))
    check("E2: 挂起时放行网页裁剪手动面板的标记为真(cutter_manual)",
          bool(holds) and holds[0].get("cutter_manual") is True)
    check("E2: 放行后接着跑完 —— 轮次不丢、没有异常停线",
          rn._failed is None and not rn.abort_event.is_set()
          and (rn._rounds_brief() or {}).get("done") == 1
          and rn.arms["armleft"].cycles == 1,
          f"failed={rn._failed} rounds={rn._rounds_brief()}")
    hist = rn.alert_center.snapshot()["history"]
    check("E2: 那条警报在放行时收掉(留痕 resumed),没有残留",
          len(hist) == 1 and hist[0]["acked_by"] == "resume"
          and rn.alert_center.active() == [] and rn.hold_status() == [],
          str(hist)[:300])
    ev = [(k, kw.get("step"), kw.get("ok")) for k, a, kw in _events(rn, r["tmp"] / "logs")
          if k == "cutter"]
    check("E2: 运行日志: 升降步 失败一条 + (轮内不再重发);推①推②照常成功",
          ev[0] == ("cutter", "lift_home", True)
          and ("cutter", "lift_mid", False) in ev
          and ("cutter", "push1", True) in ev and ("cutter", "push2", True) in ev,
          str(ev))
    kinds = [k for k, a, kw in _events(rn, r["tmp"] / "logs")]
    check("E2: 运行日志落 manual_wait / manual_resume(报告甘特里是一段等待)",
          kinds.count("manual_wait") == 1 and kinds.count("manual_resume") == 1,
          str(kinds[-20:]))
    print(f"   (E2 用时 {r['dur']}s)")


def _events(rn, logs_dir=None):
    """本次运行的 jsonl 事件(kind, arm, fields)。流水线收尾后 runlog 换成占位、
    LOG_ROOT 也恢复了,所以从本次运行自己的临时日志目录里读。"""
    files = sorted(Path(logs_dir).glob("run_*.jsonl")) if logs_dir else []
    out = []
    for f in files[-1:]:
        for line in f.read_text(encoding="utf-8").splitlines():
            try:
                r = json.loads(line)
            except ValueError:
                continue
            out.append((r.get("kind"), r.get("arm"), r))
    return out


def main():
    print("== 裁剪流水线 SIM 端到端(真实方案克隆到临时目录;臂占位、机构 SIM) ==")
    t_normal()
    t_fault()
    print("\n" + ("ALL PASS" if not FAILS else f"FAILED {len(FAILS)}: {FAILS}"))
    return 0 if not FAILS else 1


if __name__ == "__main__":
    sys.exit(main())
