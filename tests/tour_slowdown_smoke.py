#!/usr/bin/env python3
"""底盘流水线协作 · 到点减速控件 冒烟(真页面 :8001, weston 无头 + WebKitGTK)。

用法(先起 weston, 见 tour_page_smoke.py 文件头):
    WAYLAND_DISPLAY=wltour-smoke /usr/bin/python3 tests/tour_slowdown_smoke.py
    # 收尾: pkill -f 'weston.*wltour-smoke'  (该 pattern 不匹配本脚本的命令行)

验证点(两页共用一组设置, 联动最容易出错):
  T 已切到协作页; R 每轮从固定初值开始; A 三控件存在、联动函数已定义、两页一致;
  B 协作页改 → 底盘页控件与 localStorage 同步, 且不带偏沿轨模式/速度比例;
  C 底盘页改 → 协作页控件同步;
  D 协作运行中(tuLock): 三个控件含开关全锁住, 此时底盘页的改动只进记忆,
    协作表单值一个不变、零落盘、仍锁定, tuLock(false) 后全解锁;
  F 全程无 JS 运行时错误。
"启动请求体带减速三项"不在此测: 要连底盘才走得到发请求那步(后端校验另有接口实测)。

⚠ 必须对着隔离副本跑(SMOKE_URL 指向 /tmp 副本), 别对着真 :8001 —— 页面联动会
  POST /api/tour/config 写真实配置(12-02 踩过)。
"""
import json
import os
import sys
import threading

import gi

gi.require_version("Gtk", "3.0")
gi.require_version("WebKit2", "4.0")
from gi.repository import GLib, Gtk, WebKit2  # noqa: E402

URL = os.environ.get("SMOKE_URL", "")          # 必填: 隔离副本地址, 如 http://127.0.0.1:8899/
OUT, RES = {}, []
READY = threading.Event()

HOOK = r"""
window.__errs = [];
window.addEventListener('error', e => window.__errs.push('Error: ' + (e.message || e)));
window.addEventListener('unhandledrejection', e => window.__errs.push('Promise: ' + ((e.reason && (e.reason.message || e.reason)) || e.reason)));
"""


def bail(msg, code=2):
    print(msg)
    sys.stdout.flush()
    os._exit(code)


def js(code, cb):
    def done(wv, res):
        try:
            val = wv.run_javascript_finish(res).get_js_value()
            cb(val.to_string() if val else "null")
        except Exception as e:                            # noqa: BLE001
            cb(json.dumps({"__js_error": f"{type(e).__name__}: {e}"}))
    view.run_javascript(code, None, done)


def keep(step, nxt, delay=350):
    def got(s):
        try:
            OUT[step] = json.loads(s)
        except ValueError:
            OUT[step] = {"__bad_json": s[:300]}
        try:
            o = json.loads(s)
        except ValueError:
            o = None
        if isinstance(o, dict) and ("__js_error" in o or "__bad_json" in o):
            RES.append(False)
            print(f"[FAIL] {step} 步骤脚本执行  {str(o)[:300]}")
            READY.set()
        elif nxt:
            GLib.timeout_add(delay, nxt)
        else:
            READY.set()
    return got



# ---- JS 片段(每步都包成 IIFE: WebKit run_javascript 共享全局作用域, 顶层 const 会重复声明) ----
G = "const $ = id => document.getElementById(id);"
SNAP = ("const ls = k => localStorage.getItem(k);"
        "const snap = () => JSON.stringify({"
        " tu: [$('tuSlowDown').checked, $('tuSlowDist').value, $('tuSlowSpeed').value],"
        " ch: [$('chSlowDown').checked, $('chSlowDist').value, $('chSlowSpeed').value],"
        " ls: [ls('chSlowDown'), ls('chSlowDist'), ls('chSlowSpeed')],"
        " nav: $('chNavMode').value, spd: $('chSpeedRatio').value});")
# 在 p 页('tu' 协作页 / 'ch' 底盘页)的三个控件上设 开关/距离/速度 并触发 change
SET = ("const p = '%(p)s';"
       "const ids = [p + 'SlowDown', p + 'SlowDist', p + 'SlowSpeed'];"
       "$(p + 'SlowDown').checked = %(on)s; $(p + 'SlowDist').value = '%(d)s'; $(p + 'SlowSpeed').value = '%(v)s';"
       "ids.forEach(id => $(id).dispatchEvent(new Event('change', {bubbles: true})));")
LOCKED = "['tuSlowDown','tuSlowDist','tuSlowSpeed'].every(id => $(id).disabled)"


def setjs(p, on, d, v):
    """返回: 在 p 页设 开关/距离/速度 并触发 change, 再返回快照 的 JS(IIFE)。"""
    return "(function(){" + G + SNAP + (SET % {'p': p, 'on': on, 'd': d, 'v': v}) + "return snap();})()"


def on_load(v, event):
    js(HOOK, lambda _: GLib.timeout_add(900, s_reset))


def s_reset():
    # 每轮从固定初值开始(无头浏览器与往轮共用 profile); 顺带切到协作页
    js("(function(){" + G + "localStorage.clear();"
       "document.querySelector('.tab[data-tab=\"tour\"]').click();"
       "return JSON.stringify({tourTab: $('tab-tour').classList.contains('active')});})()",
       keep("T", s_r))


def s_r():
    js(setjs("tu", "false", "0.5", "0.2"), keep("R", s_a))


def s_a():
    js("(function(){" + G + SNAP +
       "return JSON.stringify({"
       "has: ['tuSlowDown','tuSlowDist','tuSlowSpeed'].every(id => !!$(id)),"
       "fn: typeof tuSettingsChanged + '/' + typeof tuActive, snap: snap()});})()",
       keep("A", s_b))


def s_b():
    # 协作页改 → 底盘页控件与 localStorage 同步
    js(setjs("tu", "true", "0.8", "0.3"), keep("B", s_c))


def s_c():
    # 底盘页改 → 协作页控件同步
    js(setjs("ch", "false", "0.6", "0.25"), keep("C", s_d))


def s_d():
    # 模拟"协作运行/暂停中": 走页面自己的 tuLock(true)、tuActive() 恒真、tuSave 计数。
    # 期望: ①三个控件(含开关)都被锁 ②此时底盘页改动 → 记忆更新(下次启动随请求带上),
    #       协作表单值一个不变、零落盘、仍锁定 ③tuLock(false) 后全部解锁。
    chdef = SET % {'p': 'ch', 'on': 'true', 'd': '1.0', 'v': '0.4'}
    js("(function(){" + G + SNAP +
       "const tids = ['tuSlowDown','tuSlowDist','tuSlowSpeed'];"
       "const vals = () => JSON.stringify(tids.map(id => [$(id).checked, $(id).value]));"
       "tuLock(true);"
       "const locked0 = " + LOCKED + ", before = vals();"
       "const realActive = tuActive, realSave = tuSave; let saved = 0;"
       "tuActive = () => true; tuSave = () => { saved++; };"
       "let err = ''; try {" + chdef + "} catch (e) { err = String(e); }"
       "tuActive = realActive; tuSave = realSave;"
       "const stillLocked = " + LOCKED + ", after = vals();"
       "tuLock(false);"
       "const unlockedAfter = tids.every(id => !$(id).disabled);"
       "return JSON.stringify({untouched: before === after, before, after, locked0, stillLocked,"
       "unlockedAfter, saves: saved, err, snap: snap()});})()",
       keep("D", s_e))


def s_e():
    s_f()


def s_f():
    js("JSON.stringify(window.__errs || ['hook 未装上'])", keep("F", None))


def expect(name, cond, extra=""):
    ok = bool(cond)
    RES.append(ok)
    print(f"[{'PASS' if ok else 'FAIL'}] {name}  {extra}")


def bad(o):
    """步骤结果是否为"脚本没跑成"。F 步的合法结果是列表(错误清单), 不算失败。"""
    return isinstance(o, dict) and ("__js_error" in o or "__bad_json" in o)


def verdict():
    if RES and not all(RES):          # 步骤脚本已失败: 不再判读
        print(f"\n==== 0 通过(步骤脚本失败) ====")
        GLib.timeout_add(200, lambda: (Gtk.main_quit(), False)[1])
        return
    O = OUT
    for k in "TRABCDF":
        if bad(O.get(k)):
            expect(f"{k} 步骤脚本执行", False, str(O.get(k))[:300])
    A, B, C, D = O.get("A", {}), O.get("B", {}), O.get("C", {}), O.get("D", {})
    a = json.loads(A["snap"]) if isinstance(A, dict) and isinstance(A.get("snap"), str) else {}
    ds = json.loads(D["snap"]) if isinstance(D, dict) and isinstance(D.get("snap"), str) else {}
    R = O.get("R", {})

    def row(o, k):                      # 取一页的 [开关, 距离, 速度] 并归一成字符串元组(JSON 回来是 list)
        return tuple(str(x) for x in (o.get(k) or []))
    INIT = ("False", "0.5", "0.2")
    expect("T 已切到协作页", O.get("T", {}).get("tourTab") is True, str(O.get("T"))[:120])
    expect("A 三控件存在, 联动函数已定义",
           A.get("has") is True and A.get("fn") == "function/function",
           f"has={A.get('has')} fn={A.get('fn')}")
    expect("R 每轮从固定初值开始(关/0.5/0.2), 两页一致",
           row(R, "tu") == row(R, "ch") == INIT, f"tu={R.get('tu')} ch={R.get('ch')}")
    expect("A 两页初值一致(同一份记忆)", bool(a) and row(a, "tu") == row(a, "ch") == INIT,
           f"tu={a.get('tu')} ch={a.get('ch')}")
    expect("B 协作页改 → 底盘页控件 + localStorage 同步",
           row(B, "tu") == row(B, "ch") == ("True", "0.8", "0.3")
           and row(B, "ls") == ("1", "0.8", "0.3"),
           f"tu={B.get('tu')} ch={B.get('ch')} ls={B.get('ls')}")
    expect("B 联动没带偏沿轨模式/速度比例",
           bool(a) and B.get("nav") == a.get("nav") and B.get("spd") == a.get("spd"),
           f"nav {a.get('nav')}→{B.get('nav')} spd {a.get('spd')}→{B.get('spd')}")
    expect("C 底盘页改 → 协作页控件同步",
           row(C, "tu") == row(C, "ch") == ("False", "0.6", "0.25"), f"tu={C.get('tu')} ch={C.get('ch')}")
    expect("D 协作运行中(tuLock): 三个控件含开关都被锁住",
           D.get("locked0") is True and D.get("stillLocked") is True and D.get("unlockedAfter") is True,
           f"locked0={D.get('locked0')} still={D.get('stillLocked')} unlockedAfter={D.get('unlockedAfter')}")
    expect("D 协作运行中: 协作表单不被碰、零落盘",
           D.get("untouched") is True and D.get("saves") == 0 and D.get("err") in ("", None),
           f"untouched={D.get('untouched')} saves={D.get('saves')} err={D.get('err')!r}")
    expect("D 运行中底盘页的改动仍进记忆(下次启动随请求带上)",
           row(ds, "ls") == ("1", "1.0", "0.4") and row(ds, "ch") == ("True", "1.0", "0.4")
           and row(ds, "tu") == ("False", "0.6", "0.25"),
           f"ls={ds.get('ls')} ch={ds.get('ch')} tu={ds.get('tu')}")
    F = O.get("F")
    errs = F if isinstance(F, list) else [F]
    expect("F 全程无 JS 运行时错误", errs == [], str(errs)[:200])
    n = sum(RES)
    print(f"\n==== {n}/{len(RES)} 通过 ====")
    READY.set()
    GLib.timeout_add(200, lambda: (Gtk.main_quit(), False)[1])


def main():
    if not URL:
        bail("必须用 SMOKE_URL 指向隔离副本(如 http://127.0.0.1:8899/); 勿对真 :8001 跑")
    if not os.environ.get("WAYLAND_DISPLAY", "").startswith("wltour"):
        bail("需要 WAYLAND_DISPLAY=wltour-smoke(先按 tour_page_smoke.py 文件头起 weston)")
    global view
    win = Gtk.Window()
    view = WebKit2.WebView()
    win.add(view)
    view.load_uri(URL)
    view.connect("load-changed", lambda v, e: on_load(v, e) if e == WebKit2.LoadEvent.FINISHED else None)

    def _verdict_when_ready():
        # 步骤全部结束(READY)后回到主循环判读; 否则 1s 后再看
        if READY.is_set():
            verdict()
            return False
        return True

    def _timeout():
        print("超时。已完成步骤:", json.dumps(OUT, ensure_ascii=False)[:1500])
        bail("超时: 页面没加载完或步骤卡住", 3)
    GLib.timeout_add(25000, _timeout)
    GLib.timeout_add(1000, _verdict_when_ready)
    win.show_all()
    Gtk.main()
    return 0 if RES and all(RES) else 1


if __name__ == "__main__":
    raise SystemExit(main())
