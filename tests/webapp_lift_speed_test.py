#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""网页端『升降速度可调』离线回归(2026-11-26)。不连 Jetson, 配置存储指向临时副本。
用法: python3 -I webapp_lift_speed_test.py"""
import copy
import hashlib
import json
import shutil
import site
import sys
import tempfile
from pathlib import Path

sys.path.append(site.getusersitepackages())
WEB = Path("/home/user/tianlian/tianlian_webapp")
sys.path.insert(0, str(WEB))

import flow_store                      # noqa: E402
import cutter_client as cc             # noqa: E402

RESULTS = []


def report(name, ok, info=""):
    RESULTS.append((name, bool(ok)))
    print(f"[{'PASS' if ok else 'FAIL'}] {name}  {info}")


# ---------- 配置存储指向临时副本(真实 flow_data 只读拷贝一次) ----------
tmp = Path(tempfile.mkdtemp(prefix="flowtest_"))
shutil.copytree(WEB / "flow_data" / "flows", tmp / "flows")
shutil.copy(WEB / "flow_data" / "flow_active.json", tmp / "flow_active.json")
REAL = (flow_store.FLOW_DIR, flow_store.FLOWS_DIR, flow_store.ACTIVE_MARK_PATH)
flow_store.FLOW_DIR, flow_store.FLOWS_DIR = tmp, tmp / "flows"
flow_store.ACTIVE_MARK_PATH = tmp / "flow_active.json"


def real_active_sha():
    """真实 flow_data 里当前激活方案文件的指纹(解析方式同 flow_store.active_flow)"""
    name = json.loads(REAL[2].read_text(encoding="utf-8")).get("name", "")
    p = REAL[1] / f"{name}.json"
    return hashlib.sha256(p.read_bytes()).hexdigest() if p.is_file() else "missing"


before_all = real_active_sha()

# ---------- T1 默认值 ----------
d = flow_store.DEFAULTS["cutter"]
cfg0 = flow_store.load_config()
report("T1 默认 lift_speed_rpm=0(=沿用 Jetson 值), 加载后的配置里也有",
       d.get("lift_speed_rpm") == 0.0 and (cfg0["cutter"] or {}).get("lift_speed_rpm") == 0.0,
       f"DEFAULTS={d.get('lift_speed_rpm')} 配置={cfg0['cutter'].get('lift_speed_rpm')}")

# ---------- T2 合法值 ----------
others0 = {k: v for k, v in cfg0["cutter"].items() if k != "lift_speed_rpm"}
okv = True
for v in (0, 10, 300, 600, "260"):
    out = flow_store.update_config({"cutter": {"lift_speed_rpm": v}})
    got = out["cutter"]["lift_speed_rpm"]
    okv = okv and got == float(v) and flow_store.load_config()["cutter"]["lift_speed_rpm"] == float(v)
    others = {k: x for k, x in out["cutter"].items() if k != "lift_speed_rpm"}
    okv = okv and others == others0
report("T2 合法值 0/10/300/600/'260' 可存可读, 其余 cutter 配置不受影响", okv)

# ---------- T3 非法值被拒且不落盘 ----------
flow_store.update_config({"cutter": {"lift_speed_rpm": 260}})
sha_ok = hashlib.sha256(flow_store.active_path().read_bytes()).hexdigest()
errs = []
for v in (5, 9, 601, 3000, -10, "abc"):
    try:
        flow_store.update_config({"cutter": {"lift_speed_rpm": v}})
        errs.append(None)
    except ValueError as e:
        errs.append(str(e))
sha_after = hashlib.sha256(flow_store.active_path().read_bytes()).hexdigest()
report("T3 非法值 5/9/601/3000/-10/'abc' 全部被拒, 配置文件未被改动",
       all(e is not None for e in errs) and sha_after == sha_ok, f"{errs}")

# ---------- T4 不带这个键的更新不会清掉已存的值 ----------
flow_store.update_config({"cutter": {"lift_speed_rpm": 260}})
flow_store.update_config({"cutter": {"enabled": True}})
flow_store.update_config({"gate": {"mode": "startup"}})
got = flow_store.load_config()["cutter"]["lift_speed_rpm"]
report("T4 其他配置更新不动已存的升速(仍为 260)", got == 260.0, f"{got}")

# ---------- T5 启动前检查: 高于 300 提醒, 不高于不提醒 ----------
def has_warn(lv):
    c = {"sim": True, "middle_revs": 10.0, "lift_speed_rpm": lv, "push_speed_rpm": 2000.0}
    m, w = flow_store._cutter_readiness(c)
    return m, [x for x in w if "升降速度" in x]
m4, w4 = has_warn(400)
m3, w3 = has_warn(300)
m0, w0 = has_warn(0)
mn, wn = has_warn(None)
report("T5 启动前检查: 400 提醒(不阻断), 300/0/缺省不提醒",
       len(w4) == 1 and "400" in w4[0] and "300" in w4[0] and not m4
       and not (w3 or w0 or wn), f"400→{w4}")
flow_store.update_config({"cutter": {"enabled": True, "sim": True, "lift_speed_rpm": 450}})
r = flow_store.readiness_cutter_test()
report("T5b 「裁剪机构测试」前置检查带上这条提醒", any("升降速度" in x and "450" in x for x in r["warnings"]),
       f"ok={r['ok']} 提醒={[x for x in r['warnings'] if '升降速度' in x]}")

# ---------- T6 CutterFlow 下发的指令参数 ----------
class RecWS:
    """替身 ws: 记录每条指令的参数, 一律回成功"""
    def __init__(self):
        self.calls = []

    def run(self, url, cmd, timeout, args=None, abort_cb=None):
        self.calls.append((cmd, dict(args or {})))
        return {"ok": True, "ms": 1, "legs": [{"leg": "x", "result": "limit_pos"}]}

    def begin(self, url, cmd, args=None, ack_timeout=4.0, abort_cb=None):
        self.calls.append((cmd, dict(args or {})))
        return 7

    def wait(self, url, handle, timeout, abort_cb=None):
        return {"ok": True, "ms": 1, "legs": [{"leg": "x", "result": "limit_pos"}]}


def run_all(cfg):
    f = cc.CutterFlow(cfg, log=lambda s: None)
    f.ws = RecWS()
    f.lift_lowest(); f.lift_highest(); f.lift_home_top()
    f.lift_revs("down", 2.5); f.lift_middle()
    f.push_cycle(None); f.push_cycle("down"); f.begin_push_cycle("up")
    return f.ws.calls


names = ["lift_lowest", "lift_highest", "lift_home_top", "lift_revs", "lift_middle",
         "push(None)", "push(down)", "begin(up)"]
base = {"sim": False, "ws_url": "ws://x", "push_speed_rpm": 2000.0, "middle_revs": 10.0}

c = run_all(dict(base))
exp = [{"dir": "down"}, {"dir": "up"}, {"dir": "up", "skip_if_at": "top"},
       {"dir": "down", "revs": 2.5}, {"dir": "down", "revs": 10.0, "skip_if_at": "middle"},
       {"speed": 2000.0}, {"lift_dir": "down", "speed": 2000.0},
       {"lift_dir": "up", "speed": 2000.0}]
got = [a for _, a in c]
report("T6a 未配升速(键缺省): 指令参数与改动前完全一致", got == exp and [x[0] for x in c[:5]] == ["lift"] * 5,
       f"{got}")

c = run_all(dict(base, lift_speed_rpm=0))
report("T6b 升速=0: 同上, 不带速度", [a for _, a in c] == exp)

c = run_all(dict(base, lift_speed_rpm=260))
got = [a for _, a in c]
ok6 = all(got[i].get("speed") == 260.0 for i in range(5)) and got[6].get("lift_speed") == 260.0 \
    and got[7].get("lift_speed") == 260.0 and "lift_speed" not in got[5] \
    and got[6].get("speed") == 2000.0 and got[5] == {"speed": 2000.0} \
    and got[3] == {"dir": "down", "revs": 2.5, "speed": 260.0} \
    and got[4] == {"dir": "down", "revs": 10.0, "skip_if_at": "middle", "speed": 260.0}
report("T6c 升速=260: 五个升降动作带 speed=260, 联动推杆带 lift_speed=260, 纯推杆不带", ok6, f"{got}")

c = run_all(dict(base, lift_speed_rpm=2000))
c2 = run_all(dict(base, lift_speed_rpm="abc"))
report("T6d 升速超上限(2000, 配置被手改)/非数字: 不下发速度",
       [a for _, a in c] == exp and [a for _, a in c2] == exp)

f = cc.CutterFlow({"sim": True, "push_speed_rpm": 2000.0, "lift_speed_rpm": 260}, log=lambda s: None)
import time
_old = time.sleep; time.sleep = lambda s: None          # SIM 里不要真睡
try:
    a = f.push_cycle("up"); b = f.begin_push_cycle("down"); d = f.lift_middle()
finally:
    time.sleep = _old
report("T6e SIM 模式下配了升速不报错", a.get("ok") and b == -1 and d.get("ok"))

# ---------- 真实配置文件自始至终没被碰 ----------
report("T7 真实 flow_data 配置文件未被测试改动", real_active_sha() == before_all)
shutil.rmtree(tmp, ignore_errors=True)

fails = [n for n, ok in RESULTS if not ok]
print(f"\n== 共 {len(RESULTS)} 项, 失败 {len(fails)} ==")
sys.exit(1 if fails else 0)
