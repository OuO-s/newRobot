#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""底盘页 / 协作页「重定位」相关 DOM 的真浏览器冒烟(只读,全程不发写请求)。

验证什么:页面真实加载后零 JS 报错;协作页「到站重定位」下拉/数值/步进条/暂停按钮的回填;
底盘页「定位与地图」卡片的默认值;用真 DOM 跑一次结果行渲染(进行中 → 成功)。
node 桩 DOM(tests/test_reloc_front.py)测不了"页面上到底有没有这个元素、回填对不对",
这里补上这一层。

安全:不对真 :8001 跑页面(页面联动会写真实协作配置,12-02 踩过)。做法是把 static/ 拷到
临时目录,由本文件自带的**只读桩后端**提供服务: 白名单 GET 透传到真后端(只读),其余 GET
回 {},POST/PUT/DELETE 一律 403 并记下来(冒烟结束时必须为 0 条)。

用法(无头合成器的起法同 tests/tour_page_smoke.py 文件头,套接字名任意):
    (cd /tmp && env -i HOME="$HOME" USER="$USER" PATH=/usr/bin:/bin \\
       XDG_RUNTIME_DIR=/run/user/1000 LD_PRELOAD=/usr/lib/aarch64-linux-gnu/libpng16.so.16:/usr/lib/aarch64-linux-gnu/libcairo.so.2:/usr/lib/aarch64-linux-gnu/libjpeg.so \\
       setsid nohup weston --backend=headless-backend.so --socket=wlreloc-smoke --idle-time=0 \\
       --width=1280 --height=900 >/tmp/weston-reloc.log 2>&1 </dev/null &)
    env -i HOME="$HOME" USER="$USER" PATH=/usr/bin:/bin XDG_RUNTIME_DIR=/run/user/1000 \\
       WAYLAND_DISPLAY=wlreloc-smoke GDK_BACKEND=wayland timeout 150 /usr/bin/python3 tests/reloc_page_smoke.py
    收尾: 在 ps 里按 `--socket=wlreloc-smoke` 找到 weston 的 pid 再 kill(别 pkill -f,会匹配到自己)。
可选参数: 上游地址(默认 http://127.0.0.1:8001)。退出码 0=全部通过。
"""
import json
import os
import shutil
import subprocess
import sys
import tempfile
import time
import urllib.error
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

WEB = Path(__file__).resolve().parents[1]
UP = sys.argv[1] if len(sys.argv) > 1 and not sys.argv[1].startswith("--") else "http://127.0.0.1:8001"
PORT = 8877                                   # 桩后端端口(只绑 127.0.0.1)
ALLOW = ("/api/tour/", "/api/chassis/relocalize/", "/api/chassis/loc_status",
         "/api/chassis/artifacts", "/api/chassis/action_current", "/api/chassis/patrol/status",
         "/api/chassis/pois", "/api/chassis/docks", "/api/chassis/power", "/api/chassis/health",
         "/api/chassis/max_speed", "/api/chassis/map_info", "/api/chassis/pose", "/api/chassis/laser",
         "/api/health", "/api/flow/status", "/api/flow/flows", "/api/flow/config",
         "/api/speed", "/api/pose_service/")


def _stub(static: Path, up: str, post_log: Path):
    """只读桩后端:静态文件来自临时副本;白名单 GET 透传;写请求 403 并记账。"""
    class H(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def _send(self, code, body, ctype="application/json"):
            data = body if isinstance(body, bytes) else json.dumps(body).encode()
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
                      ".js": "application/javascript"}.get(f.suffix, "application/octet-stream")
                return self._send(200, f.read_bytes(), ct)
            if path.startswith(ALLOW):
                try:
                    with urllib.request.urlopen(up + self.path, timeout=6) as r:
                        return self._send(r.status, r.read())
                except urllib.error.HTTPError as e:
                    return self._send(e.code, e.read())
                except Exception as e:                              # noqa: BLE001
                    return self._send(502, {"detail": str(e)})
            return self._send(200, {})

        def _write(self):
            n = int(self.headers.get("Content-Length") or 0)
            with open(post_log, "a", encoding="utf-8") as f:
                f.write(json.dumps([self.command, self.path,
                                    self.rfile.read(n)[:200].decode("utf-8", "replace")],
                                   ensure_ascii=False) + "\n")
            self._send(403, {"detail": "smoke stub: 写请求一律拒绝"})

        do_POST = do_PUT = do_DELETE = do_PATCH = _write

    ThreadingHTTPServer(("127.0.0.1", PORT), H).serve_forever()


def _get(url, timeout=6.0):
    with urllib.request.urlopen(url, timeout=timeout) as r:
        return json.loads(r.read().decode("utf-8", "replace"))


def _expectations():
    """从真后端只读取协作配置,算出页面上应该回填什么。"""
    cfg = _get(UP + "/api/tour/config")["config"]
    names = list(dict.fromkeys(str(s.get("name") or "").strip() for s in cfg["stations"]))
    names = [n for n in names if n]
    reloc = str(cfg["settings"].get("reloc_station") or "")
    opts = ["关 — 不做" if names else "关 — (路线为空)"] + [f"到 {n} 时" for n in names]
    value = reloc if reloc in names else ""
    if reloc and reloc not in names:
        opts.append(f"到 {reloc} 时(已不在路线里)")
        value = reloc
    return {"opts": opts, "value": value, "half": str(cfg["settings"].get("reloc_half_m", 2)),
            "tmo": str(cfg["settings"].get("reloc_timeout_s", 20)), "station_set": bool(reloc)}


def _smoke(url: str, exp: dict, cleanup) -> int:
    import gi
    gi.require_version("Gtk", "3.0")
    gi.require_version("WebKit2", "4.0")
    from gi.repository import GLib, Gtk, WebKit2  # noqa: E402

    HOOK = ("window.__errs=[];window.addEventListener('error',e=>window.__errs.push('Error: '+(e.message||e)"
            "+' @'+(e.filename||'').split('/').pop()+':'+(e.lineno||'')));window.addEventListener("
            "'unhandledrejection',e=>window.__errs.push('Promise: '+((e.reason&&(e.reason.message"
            "||e.reason))||e.reason)));")
    res: dict = {}
    view = None

    def finish():
        posts = cleanup()
        n_ok = sum(1 for ok, _ in res.values() if ok)
        for k, (ok, info) in res.items():
            print(f"[{'PASS' if ok else 'FAIL'}] {k}  {json.dumps(info, ensure_ascii=False)[:320]}")
        print(f"SMOKE {n_ok}/{len(res)};页面尝试的写请求 {len(posts)} 条" + (f" {posts}" if posts else ""))
        sys.stdout.flush()                      # os._exit 不刷缓冲
        os._exit(0 if n_ok == len(res) and not posts else 1)

    def bail(msg, code=2):
        cleanup()
        print("SMOKE-BAIL:", msg)
        sys.stdout.flush()
        os._exit(code)

    def js(code, cb):
        def done(wv, r):
            try:
                cb(wv.run_javascript_finish(r).get_js_value().to_string())
            except Exception as e:                                # noqa: BLE001
                bail(f"run_javascript 失败: {e}")
        view.run_javascript(code, None, done)

    def tab(name):
        return ("(()=>{const b=document.querySelector('.tab[data-tab=\"%s\"]');"
                "if(!b) return 'no-tab'; b.click(); return 'ok';})()" % name)

    def eq(**want):
        return lambda v: isinstance(v, dict) and all(v.get(k) == x for k, x in want.items())

    def same_num(key):                          # 数字输入框的 value 会被浏览器归一("2.0"→"2"): 按数值比
        return lambda x: abs(float(x) - float(exp[key])) < 1e-9

    steps = [
        ("页面加载零 JS 报错", "JSON.stringify(window.__errs)", lambda v: v == []),
        ("切到协作页", tab("tour"), lambda v: v == "ok"),
        ("协作页: 到站重定位下拉 = 关 + 路线各站, 选中已保存的站; 半边长/超时回填",
         "JSON.stringify((()=>{const s=document.getElementById('tuRelocStation');"
         "return {opts:[...s.options].map(o=>o.textContent), value:s.value,"
         "half:document.getElementById('tuRelocHalf').value,"
         "tmo:document.getElementById('tuRelocTimeout').value,"
         "tl:[...document.querySelectorAll('#tuTimeline .tu-step')].map(e=>e.textContent)}})())",
         lambda v: (eq(opts=exp["opts"], value=exp["value"])(v)
                    and same_num("half")(v["half"]) and same_num("tmo")(v["tmo"])
                    and (("重定位" in v["tl"]) == exp["station_set"])
                    and (not exp["station_set"] or v["tl"].index("重定位") == v["tl"].index("行驶") + 1))),
        ("协作页: 暂停按钮「跳过重定位继续」与新函数都在",
         "JSON.stringify({a:(TU_ACTIONS.skip_reloc||null),"
         "f:[typeof tuFillReloc,typeof tuSteps,typeof tuSettingsFromForm]})",
         lambda v: (isinstance(v, dict) and v.get("f") == ["function"] * 3
                    and isinstance(v.get("a"), dict) and v["a"].get("t") == "⏭ 跳过重定位继续")),
        ("协作页: 表单 → 设置项 含三个重定位键且为合法类型",
         "JSON.stringify(tuSettingsFromForm())",
         lambda v: (isinstance(v, dict) and isinstance(v.get("reloc_station"), str)
                    and isinstance(v.get("reloc_half_m"), (int, float)) and v.get("reloc_station") == exp["value"]
                    and same_num("reloc_half_m")(v["reloc_half_m"])
                    and same_num("reloc_timeout_s")(v["reloc_timeout_s"]))),
        ("切到底盘页", tab("chassis"), lambda v: v == "ok"),
        ("底盘页: 重定位卡片默认 静止/±2m/20s, 渲染函数存在",
         "JSON.stringify((()=>{const m=document.getElementById('chRelocMode');"
         "return {opts:[...m.options].map(o=>o.textContent), mode:m.value,"
         "area:document.getElementById('chRelocArea').value,"
         "tmo:document.getElementById('chRelocTimeout').value,"
         "f:[typeof renderRelocStatus, typeof chRelocResultText]}})())",
         eq(mode="still", area="2", tmo="20", f=["function"] * 2)),
        ("底盘页: 真 DOM 渲染 进行中 → 成功(带重试说明), 按钮复位",
         "JSON.stringify((()=>{const L=document.getElementById('chRelocLine');"
         "renderRelocStatus({running:true,action_id:1,source:'协作到站',t0:Date.now()/1000-3,seconds:3,timeout_s:20});"
         "const a=L.textContent, d1=document.getElementById('btnChRelocalize').disabled;"
         "renderRelocStatus({running:false,action_id:1,source:'协作到站',t0:Date.now()/1000-3,seconds:0.7,ok:true,reason:'',"
         "timed_out:false,lost:false,quality_before:63,quality_after:67,shift_cm:0.4,dyaw_deg:0.1,reset_done:true});"
         "return {a:a, d1:d1, b:L.textContent, d2:document.getElementById('btnChRelocalize').disabled}})())",
         lambda v: (isinstance(v, dict) and v["a"].startswith("⏳ [协作到站] 自动重定位进行中 3s") and v["d1"] is True
                    and v["b"].startswith("✅ [协作到站] 重定位成功 · 用时 0.7s · 定位质量 63→67(0~100)")
                    and "重置定位状态后重试才成功" in v["b"] and v["d2"] is False)),
        ("切页/渲染后仍零 JS 报错", "JSON.stringify(window.__errs)", lambda v: v == []),
    ]
    idx = 0

    def run_next():
        nonlocal idx
        if idx >= len(steps):
            return finish()
        name, code, check = steps[idx]
        idx += 1

        def got(s):
            try:
                v = json.loads(s)
                ok = bool(check(v))
            except Exception as e:                                 # noqa: BLE001
                v, ok = f"检查异常: {e}; 值={s[:200]}", False
            res[name] = (ok, v)
            GLib.timeout_add(400, run_next)
        js(code, got)
        return False

    def on_load(v, event):
        if event == WebKit2.LoadEvent.FINISHED:
            GLib.timeout_add(2000, run_next)

    Gtk.init([])
    cm = WebKit2.UserContentManager()
    cm.add_script(WebKit2.UserScript.new(
        HOOK, WebKit2.UserContentInjectedFrames.TOP_FRAME, WebKit2.UserScriptInjectionTime.START,
        None, None))
    view = WebKit2.WebView.new_with_user_content_manager(cm)
    view.connect("load-changed", on_load)
    win = Gtk.OffscreenWindow()
    win.add(view)
    win.show_all()
    GLib.timeout_add_seconds(90, lambda: bail("超时: 页面 90s 内没跑完"))
    view.load_uri(url)
    Gtk.main()
    return 2


def main() -> int:
    if len(sys.argv) > 1 and sys.argv[1] == "--stub":
        _stub(Path(sys.argv[2]), sys.argv[3], Path(sys.argv[4]))
    tmp = Path(tempfile.mkdtemp(prefix="reloc_smoke_"))
    post_log = tmp / "posts.jsonl"
    shutil.copytree(WEB / "static", tmp / "static")
    proc = subprocess.Popen([sys.executable, "-I", __file__, "--stub", str(tmp / "static"), UP,
                             str(post_log)], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

    def cleanup():
        proc.terminate()
        try:
            proc.wait(3)
        except Exception:                                          # noqa: BLE001
            proc.kill()
        posts = [json.loads(l) for l in post_log.read_text(encoding="utf-8").splitlines()] \
            if post_log.is_file() else []
        shutil.rmtree(tmp, ignore_errors=True)
        return posts

    exp = _expectations()                       # 上游不通/配置读不了 → 直接报错退出,不进浏览器
    url = f"http://127.0.0.1:{PORT}/"
    for _ in range(40):                         # 等桩后端起来
        try:
            urllib.request.urlopen(url, timeout=1).read()
            break
        except Exception:                                          # noqa: BLE001
            time.sleep(0.2)
    else:
        cleanup()
        print("SMOKE-BAIL: 桩后端没起来(端口 %d 被占?)" % PORT)
        return 2
    return _smoke(url, exp, cleanup)


if __name__ == "__main__":
    sys.exit(main())
