#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""流水线「点位调试」—— 无头浏览器(WebKitGTK)整页冒烟,**只读**。

验的是 node 桩 DOM 验不了的两层: 整页真实加载有没有 JS 运行时错误;调试栏/路点行
在真浏览器里到底长什么样(截图)。static 目录由参数指定(可以先验演练副本再上线)。
后端是本文件自带的**只读桩**:
  /static、/          → 参数目录里的文件
  /api/flow/config    → 真后端 GET 一份(只读), 按场景改副本: "old"=去掉 debug 块
                        (冒充还没重启到新版的网页服务);idle/calib/ready/gone=注入
                        一份调试状态(会话是假的, 实跑坐标直接用真实示教坐标)
  /api/flow/debug/status → 上面那份调试状态(old 形态回 404)
  白名单 GET          → 透传到真后端(只读);其余 GET 回 {}
  POST/PUT/DELETE/PATCH → 一律 403 并记账,结束时必须 0 条
用法(无头合成器的起法同 tests/two_level_page_smoke.py 文件头,套接字名任意):
    (cd /tmp && env -i HOME="$HOME" USER="$USER" PATH=/usr/bin:/bin \\
       XDG_RUNTIME_DIR=/run/user/1000 LD_PRELOAD=/usr/lib/aarch64-linux-gnu/libpng16.so.16:/usr/lib/aarch64-linux-gnu/libcairo.so.2:/usr/lib/aarch64-linux-gnu/libjpeg.so \\
       setsid nohup weston --backend=headless-backend.so --socket=wldbg-smoke --idle-time=0 \\
       --width=1400 --height=1600 >weston.log 2>&1 </dev/null &)
    env -i HOME="$HOME" USER="$USER" PATH=/usr/bin:/bin XDG_RUNTIME_DIR=/run/user/1000 \\
       WAYLAND_DISPLAY=wldbg-smoke GDK_BACKEND=wayland timeout 150 /usr/bin/python3 \\
       tests/debug_page_smoke.py <static 目录> <截图前缀>
退出码 0=全部通过。"""
import json
import shutil
import sys
import threading
import urllib.error
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

STATIC = Path(sys.argv[1])
PREFIX = sys.argv[2] if len(sys.argv) > 2 else "/tmp/wpd_smoke"
PORT = 8891
UP = "http://127.0.0.1:8001"
ALLOW = ("/api/health", "/api/flow/status", "/api/flow/flows", "/api/speed",
         "/api/pose_service/", "/api/camera/meta", "/api/pick/status",
         "/api/pick/depth/health", "/api/status", "/api/tour/status", "/api/chassis/",
         "/api/gripper", "/api/cartesian/", "/api/pose/", "/api/ik/", "/api/teach/")
S = {"posts": [], "mode": "old", "real": None, "debug": None, "hits": [],
     "rows": 0, "debug_mode": None}


def _row_id(a, b, low, i):
    return f"{a}|{b}|{1 if low else 0}|{i}"


def _mk_debug(mode: str, real: dict) -> dict:
    """按场景造一份调试状态。实跑坐标直接用真实示教坐标(桩不做逆解)。"""
    ar = real["config"]["arms"]["armright"]
    run, rows = {}, 0
    for name, a in ar["actions"].items():
        b = a.get("bins") or {}
        lists = [("L", False, a.get("waypoints") or [])]
        if b.get("tail"):
            lists.append(("R", False, b["tail"]))
        for hb, ws in (b.get("low") or {}).items():
            if ws:
                lists.append((hb, True, ws))
        for bin_, low, ws in lists:
            for i, w in enumerate(ws):
                p = (w.get("end_pose") or {}).get("position")
                if p:
                    run[_row_id(name, bin_, low, i)] = [round(v * 1000) for v in p]
                    rows += 1
    S["rows"] = rows
    base = {"expected": {"armleft": False, "armright": True},
            "gate_mode": "startup", "sessions": {}, "last_exit": {}}
    if mode == "calib":
        base["sessions"]["armright"] = {"arm": "armright", "state": "calibrating",
                                        "busy": True, "pbvs": True}
    elif mode == "ready":
        first = next(iter(run)) if run else None
        a, b, lo, i = first.split("|")
        at = {"action": a, "bin": b, "low": lo == "1", "index": int(i), "id": first}
        base["sessions"]["armright"] = {
            "arm": "armright", "state": "ready", "busy": False, "error": None,
            "pbvs": True, "hint": None, "calibrated_at": "2026-12-22 10:21:33",
            "adopted": False, "can_adopt": False, "delta_mm": [29.0, 0.0, -38.6],
            "rot_deg": 8.28, "rot_axis": [0, -1, 0], "n_lists": 8, "run": run,
            "at": at, "target": at, "pose": {"pos_mm": run[first], "joints": []},
            "offset_mm": [0.0, 0.0, 0.0], "offset_deg": 0.0,
            "lines": ["[10:21:33] 定标完成: Δ=[29.0, 0.0, -38.6]mm,转 8.3° 绕基座 [0, -1, 0]",
                      "[10:22:01] 已停在 B2_pick 点2(含启动 Δ 的实跑位置);微调后点「覆盖」"]}
    elif mode == "gone":
        base["last_exit"] = {"armright": {"at": "2026-12-22 10:30:00",
                                          "reason": "底盘位置变了,定标时锁存的启动 Δ 已失效"}}
    return base


def _stub():
    class H(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def _send(self, code, body, ctype="application/json"):
            data = body if isinstance(body, bytes) else json.dumps(
                body, ensure_ascii=False).encode()
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def _real(self):
            if S["real"] is None:
                with urllib.request.urlopen(UP + "/api/flow/config", timeout=8) as r:
                    S["real"] = json.loads(r.read())
                S["real"].pop("debug", None)          # 真后端将来带了也先剥掉, 由场景决定
            return S["real"]

        def do_GET(self):
            path = self.path.split("?")[0]
            if path in ("/", "/index.html") or path.startswith("/static/"):
                f = STATIC / ("index.html" if path in ("/", "/index.html")
                              else path[len("/static/"):])
                if not f.is_file():
                    return self._send(404, b"not found", "text/plain")
                ct = {".html": "text/html; charset=utf-8", ".css": "text/css",
                      ".js": "application/javascript; charset=utf-8"}.get(
                          f.suffix, "application/octet-stream")
                return self._send(200, f.read_bytes(), ct)
            if path == "/api/flow/config":
                S["hits"].append(S["mode"])
                p = json.loads(json.dumps(self._real()))      # 深拷贝,只改副本
                if S["mode"] != "old":
                    S["debug_mode"] = None                    # 场景可能换了: 下次重建
                    self._debug()
                    p["debug"] = S["debug"]
                return self._send(200, p)
            if path == "/api/flow/debug/status":
                if S["mode"] == "old":
                    return self._send(404, {"detail": "Not Found"})
                return self._send(200, self._debug() or {})

        def _debug(self):
            """当前场景对应的调试状态(场景换了就重建; 刚进会话的场景固定用一份)。"""
            if S["mode"] == "old":
                return None
            if S["debug"] is None or S["debug_mode"] != S["mode"]:
                S["debug"] = _mk_debug(S["mode"], S["real"] or self._real())
                S["debug_mode"] = S["mode"]
            return S["debug"]
            if path.startswith(ALLOW):
                try:
                    with urllib.request.urlopen(UP + self.path, timeout=6) as r:
                        return self._send(r.status, r.read(),
                                          r.headers.get("Content-Type", "application/json"))
                except urllib.error.HTTPError as e:
                    return self._send(e.code, e.read())
                except Exception as e:                          # noqa: BLE001
                    return self._send(502, {"detail": str(e)})
            return self._send(200, {})

        def _write(self):
            n = int(self.headers.get("Content-Length") or 0)
            S["posts"].append([self.command, self.path,
                               self.rfile.read(n)[:200].decode("utf-8", "replace")])
            self._send(403, {"detail": "smoke stub: 写请求一律拒绝"})
        do_POST = do_PUT = do_DELETE = do_PATCH = _write
    ThreadingHTTPServer(("127.0.0.1", PORT), H).serve_forever()


RES = {}
view = None


def _finish():
    n_ok = sum(1 for ok, _ in RES.values() if ok)
    for k, (ok, info) in RES.items():
        print(f"[{'PASS' if ok else 'FAIL'}] {k}  {json.dumps(info, ensure_ascii=False)[:560]}")
    print(f"SMOKE {n_ok}/{len(RES)};页面尝试的写请求 {len(S['posts'])} 条"
          + (f" {S['posts']}" if S["posts"] else "") + f";config 命中 {S['hits']}")
    sys.stdout.flush()
    sys.exit(0 if n_ok == len(RES) and not S["posts"] else 1)


def main():
    global view
    import gi
    gi.require_version("Gtk", "3.0")
    gi.require_version("WebKit2", "4.0")
    from gi.repository import GLib, Gtk, WebKit2
    threading.Thread(target=_stub, daemon=True).start()
    HOOK = ("window.__errs=[];window.addEventListener('error',e=>window.__errs.push('Error: '+(e.message||e)"
            "+' @'+(e.filename||'').split('/').pop()+':'+(e.lineno||'')));window.addEventListener("
            "'unhandledrejection',e=>window.__errs.push('Promise: '+((e.reason&&(e.reason.message"
            "||e.reason))||e.reason)));")
    OUT = PREFIX
    idx = 0

    def shot(name):
        def cb(wv, r):
            try:
                wv.get_snapshot_finish(r).write_to_png(f"{OUT}_{name}.png")
            except Exception as e:                             # noqa: BLE001
                RES["截图"] = (False, {"err": str(e)})
        view.get_snapshot(WebKit2.SnapshotRegion.VISIBLE,
                          WebKit2.SnapshotOptions.NONE, None, cb)

    def js(code, cb):
        def done(wv, r):
            try:
                cb(wv.run_javascript_finish(r).get_js_value().to_string())
            except Exception as e:                             # noqa: BLE001
                RES["JS 执行异常"] = (False, {"err": str(e), "code": code[:120]})
                _finish()
        view.run_javascript(code, None, done)

    T = "document.getElementById('tab-flow')"
    BAR = ("(()=>{const bar=(k)=>{const b=document.getElementById('flDbg'+k);if(!b)return null;"
           "const vis=[...b.querySelectorAll('button')].filter(x=>!x.hidden&&x.offsetParent!==null)"
           ".map(x=>x.dataset.op+(x.dataset.pbvs?' pbvs='+x.dataset.pbvs:'')+(x.disabled?' 灰':''));"
           "return {shown:getComputedStyle(b).display!=='none',vis,"
           "state:(document.getElementById('flDbgState'+k)||{}).textContent||'',"
           "padShown:!document.getElementById('flDbgPad'+k).hidden,"
           "read:(document.getElementById('flDbgRead'+k)||{}).textContent||'',"
           "log:(document.getElementById('flDbgLog'+k)||{}).textContent||''};};return bar;})()")
    COUNT = ("JSON.stringify((()=>{const t=" + T + ";const txt=t.textContent;const bar=" + BAR + ";"
             "return {errs:window.__errs,shown:getComputedStyle(t).display!=='none',"
             "L:bar('L'),R:bar('R'),"
             "go:t.querySelectorAll('[data-op=\"dbggo\"]').length,"
             "run:(txt.match(/实跑 \\[/g)||[]).length,"
             "lit:[...t.querySelectorAll('[data-wp]')].filter(e=>e.style.background).map(e=>e.dataset.wp),"
             "wp:t.querySelectorAll('[data-wp]').length,"
             "wpow:t.querySelectorAll('[data-op=\"wpow\"]').length,"
             "ver:[...document.scripts].map(s=>s.src.split('v=')[1]||'').filter(Boolean)}})())")
    SCROLL = ("JSON.stringify((()=>{const b=document.getElementById('flDbgR');"
              "b.scrollIntoView({block:'start'});const r=b.getBoundingClientRect();"
              "return {w:Math.round(r.width),h:Math.round(r.height),top:Math.round(r.top),vh:innerHeight}})())")

    def errs_empty(v):
        return isinstance(v, dict) and v.get("errs") == []

    def bars_hidden(v):
        return v.get("L", {}).get("shown") is False and v.get("R", {}).get("shown") is False

    STEPS = [
        ("页面加载(旧后端形态: 配置里没有 debug 块): 整页零 JS 运行时错误", None, 4500, COUNT,
         lambda v: errs_empty(v) and v.get("shown") is False),
        ("切到『双臂流水线』页", lambda: None, 0,
         "(()=>{document.querySelector('.tab[data-tab=\"flow\"]').click();"
         "return JSON.stringify('clicked')})()",
         lambda v: v == "clicked"),
        (None, None, 1800, COUNT,                        # 旧后端: 调试栏不出, 路点行不加东西
         lambda v: errs_empty(v) and v.get("shown") and bars_hidden(v)
         and v.get("go") == 0 and v.get("run") == 0 and v.get("wp") > 0
         and v.get("L", {}).get("state") == "" and v.get("R", {}).get("state") == ""),
        ("@shot 旧后端形态", None, 0, None, None),
        ("换成新后端·未进调试, 刷新", lambda: S.__setitem__("mode", "idle"), 0,
         "(flRefresh().then(()=>{window.__r='done'}),JSON.stringify('started'))",
         lambda v: v == "started"),
        (None, None, 1800, COUNT,
         lambda v: errs_empty(v) and v.get("L", {}).get("shown") and v.get("R", {}).get("shown")
         and sorted(v["R"]["vis"]) == ["dbgstart pbvs=0", "dbgstart pbvs=1"]
         and v["L"]["vis"] == ["dbgstart pbvs=0"]           # 左臂启动不做 PBVS: 只出「不开 PBVS」
         and "不含 PBVS Δ" in v["R"]["state"] and "不做 PBVS" in v["L"]["state"]
         and not v["R"]["padShown"] and v.get("go") == 0 and v.get("run") == 0),
        ("@shot 新后端未进调试", None, 0, None, None),
        ("新后端·定标中, 刷新并等一拍轮询", lambda: S.__setitem__("mode", "calib"), 0,
         "(flRefresh().then(()=>{window.__r='done'}),JSON.stringify('started'))",
         lambda v: v == "started"),
        (None, None, 1800, COUNT,
         lambda v: errs_empty(v) and "定标中" in v["R"]["state"]
         and sorted(v["R"]["vis"]) == ["dbgexit", "dbgrecal 灰", "dbgstop"]
         and not v["R"]["padShown"] and v.get("go") == 0),
        ("新后端·就绪带 Δ, 刷新并等一拍轮询", lambda: S.__setitem__("mode", "ready"), 0,
         "(flRefresh().then(()=>{window.__r='done'}),JSON.stringify('started'))",
         lambda v: v == "started"),
        (None, None, 2200, COUNT,
         lambda v: errs_empty(v) and "Δ = [29, 0, -38.6] mm" in v["R"]["state"]
         and "转 8.28°" in v["R"]["state"] and v["R"]["padShown"]
         and sorted(x for x in v["R"]["vis"] if not x.startswith("dbgjog"))
         == ["dbgexit", "dbgrecal", "dbgstop 灰"]
         and sum(x.startswith("dbgjog") for x in v["R"]["vis"]) == 12   # 点动区展开
         and v.get("go") == S["rows"] and v.get("run") == S["rows"]
         and v["R"]["read"].startswith("当前 [") and "停在 " in v["R"]["read"]
         and "实跑位" in v["R"]["read"] and "定标完成" in v["R"]["log"]
         and len(v.get("lit") or []) == 1 and v.get("wpow") > 0),
        ("@shot 新后端就绪带Δ", None, 0, None, None),
        ("会话自动失效(底盘挪了), 等一拍轮询", lambda: S.__setitem__("mode", "gone"), 0,
         "(flDbgTick().then(()=>{window.__r='done'}),JSON.stringify('started'))",
         lambda v: v == "started"),
        (None, None, 1500, COUNT,
         lambda v: errs_empty(v) and v.get("go") == 0 and v.get("run") == 0
         and len(v.get("lit") or []) == 0 and v["R"]["read"] == ""
         and sorted(v["R"]["vis"]) == ["dbgstart pbvs=0", "dbgstart pbvs=1"]
         and "不含 PBVS Δ" in v["R"]["state"]),
        ("全部场景走完仍零 JS 运行时错误; 路点行的 data-wp 还在", None, 0, COUNT,
         lambda v: errs_empty(v) and v.get("wp") > 0),
    ]

    def run_next():
        nonlocal idx
        if idx >= len(STEPS):
            return _finish()
        name, setup, wait, code, chk = STEPS[idx]
        idx += 1
        if setup:
            setup()

        def go():
            if code is None:                    # 截图步: 先把右臂调试栏滚到视口顶部
                def after(s):
                    RES["滚动到右臂调试栏(" + name.split()[1] + ")"] = (True, json.loads(s))
                    shot(name.split()[1].replace(" ", "_").replace("·", "_"))
                    GLib.idle_add(run_next)
                js(SCROLL, after)
                return
            js(code, lambda s: _got(name, s, chk))
        if wait:
            GLib.timeout_add(wait, go)
        else:
            GLib.idle_add(go)

    def _got(name, s, chk):
        try:
            v = json.loads(s)
            ok = bool(chk(v))
        except Exception as e:                                 # noqa: BLE001
            v, ok = {"err": str(e), "raw": str(s)[:300]}, False
        RES[f"{RES and len(RES) + 1}·{name or '(续)'}"] = (ok, v)     # 键带序号: 无名步骤不互相覆盖
        run_next()

    started = []

    def on_load(wv, event):
        if event == WebKit2.LoadEvent.FINISHED and not started:
            started.append(1)
            GLib.timeout_add(600, run_next)

    def bail(msg):
        print("SMOKE-BAIL:", msg)
        sys.stdout.flush()
        sys.exit(2)

    Gtk.init([])
    cm = WebKit2.UserContentManager()
    cm.add_script(WebKit2.UserScript.new(
        HOOK, WebKit2.UserContentInjectedFrames.TOP_FRAME,
        WebKit2.UserScriptInjectionTime.START, None, None))
    view = WebKit2.WebView.new_with_user_content_manager(cm)
    view.connect("load-changed", on_load)
    win = Gtk.OffscreenWindow()
    win.set_default_size(1400, 1500)
    win.add(view)
    win.show_all()
    view.load_uri(f"http://127.0.0.1:{PORT}/")
    GLib.timeout_add_seconds(120, lambda: bail("整体超时 120s"))
    Gtk.main()


if __name__ == "__main__":
    main()
