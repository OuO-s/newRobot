#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""B4 分层放料 + 动作「直线」复选框 —— 无头浏览器(WebKitGTK)整页冒烟,**只读**。

验的是 node 桩 DOM 验不了的两层: 整页真实加载有没有 JS 运行时错误;B4 动作块里
新子块到底长什么样(旧后端形态=一行提示 / 新后端形态=开关 + 两列高位点)。
static 目录由参数指定(可以先验演练副本再上线)。后端是本文件自带的**只读桩**:
  /static、/          → 参数目录里的文件
  /api/flow/config    → 真后端 GET 一份(只读),按场景原样回("old")或注入
                        two_level/high 键冒充新版后端("new") —— 不写任何真实配置
  白名单 GET          → 透传到真后端(只读);其余 GET 回 {}
  POST/PUT/DELETE     → 一律 403 并记账,结束时必须 0 条
用法(无头合成器的起法同 tests/alert_banner_smoke.py 文件头,套接字名任意):
    (cd /tmp && env -i HOME="$HOME" USER="$HOME" PATH=/usr/bin:/bin \\
       XDG_RUNTIME_DIR=/run/user/1000 LD_PRELOAD=/usr/lib/aarch64-linux-gnu/libpng16.so.16:/usr/lib/aarch64-linux-gnu/libcairo.so.2:/usr/lib/aarch64-linux-gnu/libjpeg.so \\
       setsid nohup weston --backend=headless-backend.so --socket=wltwo-smoke --idle-time=0 \\
       --width=1400 --height=1600 >/tmp/weston-two.log 2>&1 </dev/null &)
    env -i HOME="$HOME" USER="$USER" PATH=/usr/bin:/bin XDG_RUNTIME_DIR=/run/user/1000 \\
       WAYLAND_DISPLAY=wltwo-smoke GDK_BACKEND=wayland timeout 150 /usr/bin/python3 page_smoke.py <static 目录> <截图前缀>
退出码 0=全部通过。"""
import json
import shutil
import sys
import tempfile
import threading
import time
import urllib.error
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

STATIC = Path(sys.argv[1])
PREFIX = sys.argv[2] if len(sys.argv) > 2 else "/tmp/twolevel_smoke"
PORT = 8879
UP = "http://127.0.0.1:8001"
ALLOW = ("/api/health", "/api/flow/status", "/api/flow/flows", "/api/speed",
         "/api/pose_service/", "/api/camera/meta", "/api/pick/status",
         "/api/pick/depth/health", "/api/status", "/api/tour/status", "/api/chassis/",
         "/api/gripper", "/api/cartesian/", "/api/pose/", "/api/ik/", "/api/teach/")
S = {"posts": [], "mode": "pre", "real": None, "hits": []}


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
                if S["real"] is None:
                    with urllib.request.urlopen(UP + self.path, timeout=8) as r:
                        S["real"] = json.loads(r.read())
                p = json.loads(json.dumps(S["real"]))          # 深拷贝,只改副本
                ar = p["config"]["arms"]["armright"]
                b4 = ar["actions"]["B4_place"]
                if S["mode"] == "pre":
                    # 冒充还没到新版的旧后端: 去掉两个新键(只改这份副本,不写真实配置)
                    ar["bins"].pop("two_level", None)
                    b4["bins"].pop("low", None)
                elif S["mode"] == "new":
                    # 新版后端: 左仓启用 + 借左仓原点位当一个假的低位点
                    ar["bins"]["two_level"] = {"L": True, "R": False}
                    lo = json.loads(json.dumps(b4["waypoints"][0]))
                    lo["joints_deg"][0] += 1.5
                    lo["created"] = "2026-12-10 11:11:11"
                    b4["bins"]["low"] = {"L": [lo], "R": []}
                return self._send(200, p)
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
        print(f"[{'PASS' if ok else 'FAIL'}] {k}  {json.dumps(info, ensure_ascii=False)[:520]}")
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
    COUNT = ("JSON.stringify((()=>{const t=" + T + ";const txt=t.textContent;const add="
             "[...t.querySelectorAll('[data-op=\"add\"][data-act=\"B4_place\"]')]"
             ".map(b=>[b.dataset.bin,b.dataset.low||'0']);"
             "const cb=[...t.querySelectorAll('[data-op=\"twolevel\"]')].map(c=>[c.dataset.bin,c.checked]);"
             "const L=s=>[...t.querySelectorAll('[data-op=\"add\"]')].filter(b=>b.dataset.act===s"
             "&&b.dataset.low==='1').length;"
             "const bb=t.querySelector('[data-op=\"add\"][data-act=\"B4_place\"][data-bin=\"L\"][data-low=\"0\"]');"
             "const k=[...bb.closest('div').parentNode.parentNode.parentNode.children]"
             ".map(x=>x.textContent.replace(/\s+/g,' ').slice(0,8));"
             "return {errs:window.__errs,shown:getComputedStyle(t).display!=='none',"
             "twolevel:cb.length,cb,add,low1:t.querySelectorAll('[data-low=\"1\"]').length,"
             "hint:txt.includes('网页服务重启到新版'),first:(txt.match(/· 高位\(默认\)/g)||[]).length,"
             "note:(txt.match(/分层放料\(自动/g)||[]).length,b3:L('B3_transfer'),b5:L('B5_extra'),"
             "lin:t.querySelectorAll('[data-op=\"lin\"]').length,"
             "linB4:(t.querySelector('[data-op=\"lin\"][data-act=\"B4_place\"]')||{}).checked,"
             "order:(k.length===4&&k[1].indexOf('分层放料')>=0&&k[2].indexOf('共享段')>=0)}})())")
    # 把 B4 整块(原点位左列的条 → 面板 → 两列 → 整块)滚到视口顶部
    SCROLL = ("JSON.stringify((()=>{const t=" + T + ";const b=t.querySelector('[data-op=\"add\"]"
              "[data-act=\"B4_place\"][data-bin=\"L\"][data-low=\"0\"]');"
              "const box=b.closest('div').parentNode.parentNode.parentNode;"
              "box.scrollIntoView({block:'start'});const r=box.getBoundingClientRect();"
              "return {w:Math.round(r.width),h:Math.round(r.height),top:Math.round(r.top),"
              "vh:innerHeight,titles:[...box.querySelectorAll('b')].map(x=>x.textContent)}})())")

    def errs_empty(v):
        return isinstance(v, dict) and v.get("errs") == []

    STEPS = [
        ("页面加载(旧后端形态: 配置里去掉 two_level/low): 整页零 JS 运行时错误", None, 4500, COUNT,
         lambda v: errs_empty(v) and v.get("shown") is False),
        ("切到『双臂流水线』页", lambda: None, 0,
         "(()=>{document.querySelector('.tab[data-tab=\"flow\"]').click();"
         "return JSON.stringify('clicked')})()",
         lambda v: v == "clicked"),
        (None, None, 1800, COUNT,
         lambda v: errs_empty(v) and v.get("shown") and v.get("twolevel") == 0
         and v.get("low1") == 0 and v.get("hint") is True and v.get("first") == 2
         and v.get("note") == 0 and sorted(v.get("add") or []) == [["L", "0"], ["R", "0"]]),
        ("@shot 旧后端形态", None, 0, None, None),
        ("换成新后端形态(配置带 two_level/low)并刷新", lambda: S.__setitem__("mode", "new"), 0,
         "(window.__r=null,flRefresh().then(()=>{window.__r='done'}),JSON.stringify('started'))",
         lambda v: v == "started"),
        (None, None, 1800, COUNT,
         lambda v: errs_empty(v) and v.get("twolevel") == 2
         and v.get("cb") == [["L", True], ["R", False]]
         and sorted(v.get("add") or []) == [["L", "0"], ["L", "1"], ["R", "0"], ["R", "1"]]
         and v.get("hint") is False and v.get("first") == 2 and v.get("note") == 1
         and v.get("b3") == 0 and v.get("b5") == 0 and v.get("low1") == 14
         and v.get("order") is True),
        ("@shot 新后端形态", None, 0, None, None),
        (None, None, 0, COUNT,      # 两个臂都在同一个 tab 里: 右臂 6 行 + 左臂 2 行
         lambda v: errs_empty(v) and v.get("lin") == 8 and v.get("linB4") is True),
        ("全部场景走完仍零 JS 运行时错误", None, 0, COUNT, errs_empty),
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
            if code is None:                    # 截图步: 先把 B4 块滚到视口顶部
                def after(s):
                    RES["滚动到 B4 块(" + name.split()[1] + ")"] = (True, json.loads(s))
                    shot(name.split()[1].replace(" ", "_"))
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
