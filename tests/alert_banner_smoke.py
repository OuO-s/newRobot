#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""告警横幅 —— 无头浏览器(WebKitGTK)冒烟,**只读**: 全程对真后端不发写请求。

node 桩 DOM(tests/test_pick_front.py)验的是逻辑;这里真实加载整页,补两层它验不了的:
  1) 运行时 JS 错误: 横幅段的初始化在脚本顶层,一旦抛错会连带中断其后的全部脚本,整页失效;
  2) 页面上横幅到底长什么样(配色/按钮/文字),逐个状态截图到 /tmp/alert_smoke_*.png。
状态全部来自本文件自带的**只读桩后端**(/api/alerts 由脚本逐场景预设;白名单 GET 透传到
真后端只读,其余 GET 回 {},POST/PUT/DELETE 一律 403 并记账,冒烟结束时必须 0 条)。

用法(无头合成器的起法同 tests/tour_page_smoke.py 文件头,套接字名任意):
    (cd /tmp && env -i HOME="$HOME" USER="$HOME" PATH=/usr/bin:/bin \\
       XDG_RUNTIME_DIR=/run/user/1000 LD_PRELOAD=/usr/lib/aarch64-linux-gnu/libpng16.so.16:/usr/lib/aarch64-linux-gnu/libcairo.so.2:/usr/lib/aarch64-linux-gnu/libjpeg.so \\
       setsid nohup weston --backend=headless-backend.so --socket=wlalert-smoke --idle-time=0 \\
       --width=1280 --height=900 >/tmp/weston-alert.log 2>&1 </dev/null &)
    env -i HOME="$HOME" USER="$USER" PATH=/usr/bin:/bin XDG_RUNTIME_DIR=/run/user/1000 \\
       WAYLAND_DISPLAY=wlalert-smoke GDK_BACKEND=wayland timeout 150 /usr/bin/python3 tests/alert_banner_smoke.py
    收尾: 在 ps 里按 `--socket=wlalert-smoke` 找到 weston 的 pid 再 kill(别 pkill -f,会匹配到自己)。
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

WEB = Path(__file__).resolve().parents[1]
UP = "http://127.0.0.1:8001"
PORT = 8878
ALLOW = ("/api/health", "/api/flow/status", "/api/flow/flows", "/api/flow/config",
         "/api/speed", "/api/pose_service/", "/api/camera/meta", "/api/pick/status",
         "/api/pick/depth/health", "/api/status", "/api/tour/status", "/api/chassis/",
         "/api/gripper", "/api/cartesian/", "/api/pose/", "/api/ik/", "/api/teach/")
NOW = time.strftime("%Y-%m-%d %H:%M:%S")
WARN = {"id": 21, "level": "warn", "code": "pick_low_material", "source": "flow",
        "arm": "armleft", "title": "料量不足", "key": "pick_low_material",
        "message": "料量预警: 箱内可吸 1 袋,本轮剩余+下一轮需 2 袋(还差 1 袋) —— 请准备补料"
                   "(不暂停;吸完没料会暂停在那里等补料)",
        "reason": "可吸 1 袋 < 需求 2 袋", "created_at": NOW, "count": 3, "hold": None}
ALARM = {"id": 22, "level": "alarm", "code": "pick_no_target", "source": "flow",
         "arm": "armleft", "title": "无可吸目标",
         "message": "物料检测没有可吸的目标: 流水线已暂停(臂停在当前位,手上无料) —— "
                    "请补料(或到『物料检测』页检查检测配置/光照/相机)后点继续 —— 继续后将重新扫描,按顺序吸取",
         "reason": "检测为空(或深度全部无效)", "created_at": NOW, "count": 1}
HELD = {"signal_id": 22, "level": "alarm", "code": "pick_no_target", "source": "flow",
        "arm": "armleft", "message": ALARM["message"], "reason": ALARM["reason"],
        "owner": "flow", "action": "rescan", "label": "▶ 继续(重新扫描)",
        "fix": "请补料(或到『物料检测』页检查检测配置/光照/相机)后点继续 —— 继续后将重新扫描,按顺序吸取",
        "title": "无可吸目标", "resume_api": "/api/alerts/resume", "cutter_manual": False,
        "waited_s": 12.4}
RESTART = {"id": 31, "level": "alarm", "code": "cutter_unreachable", "source": "flow",
           "title": "启动被拦",
           "message": "裁剪机构不可控,流水线未启动(机械臂未动) —— 裁剪机构预检未通过: "
                      "Jetson ws 连不上。检查 Jetson 上的 ws_control 是否在跑、驱动器供电、网线;"
                      "处理完点「重新启动流水线」(会重新预检)",
           "reason": "裁剪机构预检未通过: Jetson ws 连不上", "created_at": NOW, "count": 1}
RESTART_HELD = {"signal_id": 31, "level": "alarm", "code": "cutter_unreachable",
                "source": "flow", "message": RESTART["message"],
                "reason": RESTART["reason"], "owner": "flow_restart", "action": "restart",
                "label": "▶ 重新启动流水线", "title": "启动被拦",
                "fix": "继续 = 按上次的启动参数重新启动流水线(前置检查会重做一遍)。",
                "waited_s": 3.1}
S = {"mode": "new", "snap": {"ok": True, "active": [], "paused": [], "history": [],
                             "webhook_url": ""}, "legacy": {}, "posts": []}


def _snap(active, paused=()):
    return {"ok": True, "active": list(active), "paused": list(paused),
            "history": [], "webhook_url": "", "resume_api": "/api/alerts/resume"}


def _stub(static: Path):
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
                f = static / ("index.html" if path in ("/", "/index.html")
                               else path[len("/static/"):])
                if not f.is_file():
                    return self._send(404, b"not found", "text/plain")
                ct = {".html": "text/html; charset=utf-8", ".css": "text/css",
                      ".js": "application/javascript; charset=utf-8"}.get(
                          f.suffix, "application/octet-stream")
                return self._send(200, f.read_bytes(), ct)
            if path == "/api/alerts":
                if S["mode"] == "404":
                    return self._send(404, {"detail": "Not Found"})
                return self._send(200, S["snap"])
            if path == "/api/intervention":
                return self._send(200, S["legacy"])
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
OUT = "/tmp"


def _finish():
    n_ok = sum(1 for ok, _ in RES.values() if ok)
    for k, (ok, info) in RES.items():
        print(f"[{'PASS' if ok else 'FAIL'}] {k}  {json.dumps(info, ensure_ascii=False)[:420]}")
    print(f"SMOKE {n_ok}/{len(RES)};页面尝试的写请求 {len(S['posts'])} 条"
          + (f" {S['posts']}" if S["posts"] else ""))
    sys.stdout.flush()
    sys.exit(0 if n_ok == len(RES) and not S["posts"] else 1)


def main():
    global view
    import gi
    gi.require_version("Gtk", "3.0")
    gi.require_version("WebKit2", "4.0")
    from gi.repository import GLib, Gtk, WebKit2
    tmp = Path(tempfile.mkdtemp(prefix="alert_smoke_"))
    shutil.copytree(WEB / "static", tmp / "static")
    threading.Thread(target=_stub, args=(tmp / "static",),
                         daemon=True).start()
    HOOK = ("window.__errs=[];window.addEventListener('error',e=>window.__errs.push('Error: '+(e.message||e)"
            "+' @'+(e.filename||'').split('/').pop()+':'+(e.lineno||'')));window.addEventListener("
            "'unhandledrejection',e=>window.__errs.push('Promise: '+((e.reason&&(e.reason.message"
            "||e.reason))||e.reason)));"
            "window.confirm=(m)=>{window.__cf=String(m);return false;};")   # 确认框一律"取消"并记下文案
    idx = 0

    def shot(name):
        def cb(wv, r):
            try:
                wv.get_snapshot_finish(r).write_to_png(f"{OUT}/alert_smoke_{name}.png")
            except Exception as e:                             # noqa: BLE001
                RES.setdefault("截图", (False, {}))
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

    DOM = ("JSON.stringify((()=>{const g=i=>document.getElementById(i);const vis=e=>!!e&&e.style.display!=='none';"
           "return {shown:vis(g('ivBanner')),cls:g('ivBanner').className,ico:g('ivIco').textContent,"
           "msg:g('ivMsg').textContent,sub:g('ivSub').textContent,"
           "ack:vis(g('ivAck')),ackTxt:g('ivAck').textContent,resume:vis(g('ivResume')),"
           "resumeTxt:g('ivResume').textContent,stop:vis(g('ivStop')),sound:g('ivSound').textContent,"
           "errs:window.__errs}})())")

    def state(**want):
        return lambda v: isinstance(v, dict) and all(v.get(k) == x for k, x in want.items())

    def errs_empty(v):
        return isinstance(v, dict) and v.get("errs") == []

    def set_new(snap):
        def go():
            S["mode"] = "new"
            S["snap"] = snap
        return go

    STEPS = [
        ("页面加载: 整页零 JS 运行时错误(横幅段在脚本顶层,抛错会连累后面的脚本)",
         lambda: set_new(_snap([]))(), 3500, DOM,
         lambda v: errs_empty(v) and v.get("shown") is False and v.get("sound") == "🔊"),
        ("预警(料量不足): 黄底⚠️、「知道了」、无继续/无停止", set_new(_snap([WARN])), 3000, DOM,
         lambda v: errs_empty(v) and v.get("shown") and v.get("cls") == "iv-banner warn"
         and v.get("ico") == "⚠️" and v.get("ack") and v.get("ackTxt") == "✔ 知道了"
         and not v.get("resume") and not v.get("stop")
         and "第 3 次提醒" in (v.get("sub") or "")),
        ("@shot warn", None, 0, None, None),
        ("警报+暂停(无可吸目标)+另有预警: 红底、专属「继续(重新扫描)」、「停止」、无「已处理」",
         set_new(_snap([dict(ALARM, hold={k: HELD[k] for k in ("owner", "arm", "action", "label",
                                                              "fix", "title", "cutter_manual", "waited_s")}),
                        WARN], [HELD])), 3000, DOM,
         lambda v: errs_empty(v) and v.get("cls") == "iv-banner alarm" and v.get("ico") == "🚨"
         and v.get("resume") and v.get("resumeTxt") == "▶ 继续(重新扫描)"
         and v.get("stop") and not v.get("ack")
         and "已暂停" in (v.get("sub") or "") and "另有 1 条" in (v.get("sub") or "")),
        ("@shot alarm", None, 0, None, None),
        ("@click 继续(取消)", None, 0,
         "(window.__r=null,(async()=>{document.getElementById('ivResume').click();"
         "await new Promise(r=>setTimeout(r,500));window.__r=JSON.stringify({cf:window.__cf||'',"
         "resumeStill:document.getElementById('ivResume').style.display!=='none'});})(),"
         "JSON.stringify('started'))",
         lambda v: v == "started"),
        ("点「继续」: 确认框写明放行前要做什么(补料)+ 注意手;取消则不放行",
         None, 1500, "window.__r || 'null'",
         lambda v: "请补料" in v.get("cf", "") and "手已离开" in v.get("cf", "")
         and v.get("resumeStill") is True),
        ("启动被拦的「重新启动」: 按钮文字照后端,不给「停止」",
         set_new(_snap([dict(RESTART, hold={"owner": "flow_restart", "action": "restart",
                                            "since": time.time()})], [RESTART_HELD])),
         3000, DOM,
         lambda v: errs_empty(v) and v.get("resumeTxt") == "▶ 重新启动流水线"
         and not v.get("stop")),
        ("@shot restart", None, 0, None, None),
        ("服务还是旧版(/api/alerts 404): 自动回退旧接口,横幅照常工作",
         lambda: (S.__setitem__("mode", "404"),
                  S.__setitem__("legacy", {"ok": True, "active": True, "webhook_url": "",
                                           "signal": {"id": 41, "code": "flow_stopped",
                                                      "source": "flow", "title": "流水线异常停止",
                                                      "message": "流水线异常停止: 跟随轨迹失败 —— 臂停在当前位",
                                                      "reason": "tracking fault", "created_at": NOW}})), 3000, DOM,
         lambda v: errs_empty(v) and v.get("cls") == "iv-banner alarm"
         and "跟随轨迹失败" in (v.get("msg") or "") and v.get("ack")
         and v.get("ackTxt") == "✔ 已处理"),
        ("静音开关: 🔊 → 🔊静 → 恢复", None, 0,
         "(()=>{const b=document.getElementById('ivSound');b.click();const a=b.textContent;"
         "b.click();return JSON.stringify({a:a,b:b.textContent});})()",
         lambda v: v.get("a") == "🔇" and v.get("b") == "🔊"),
        ("全部场景走完仍零 JS 运行时错误", None, 0, DOM, errs_empty),
    ]

    def run_next():
        nonlocal idx
        if idx >= len(STEPS):
            shutil.rmtree(tmp, ignore_errors=True)
            return _finish()
        name, setup, wait, code, chk = STEPS[idx]
        idx += 1
        if setup:
            setup()

        def go():
            if code is None:                    # 截图步
                shot(name.split()[1])
                GLib.idle_add(run_next)         # 别 return 它的返回值: 真值=让 GLib 再调一次本回调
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
            v, ok = {"err": str(e), "raw": s[:300]}, False
        RES[name] = (ok, v)
        run_next()

    started = []

    def on_load(wv, event):
        # 页面可能有二次加载(如预览流重连): 步骤链只起一次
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
    win.set_default_size(1280, 720)
    win.add(view)
    win.show_all()
    GLib.timeout_add(90000, lambda: bail("SMOKE TIMEOUT: 页面 90s 内没跑完"))
    view.load_uri(f"http://127.0.0.1:{PORT}/")
    Gtk.main()


if __name__ == "__main__":
    main()
