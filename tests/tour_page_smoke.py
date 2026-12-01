#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""底盘流水线协作页 —— 无头浏览器(WebKitGTK)冒烟测试,**只读**: 全程不发 POST。

jsc_check.py 只验语法;这里真实加载网页,抓运行时 JS 错误(协作段的初始化在
脚本顶层,一旦抛错会连带中断其后的「启动」段,整页受影响),再切到协作页读
DOM,并用**内存里的假数据**演练 暂停态渲染 / 路线表 / 姿态格(不落到后端)。

本机没有 node/浏览器自动化,用 weston 无头合成器 + PyGObject 驱动 WebKitGTK:

    # 1) 无头合成器(本机 weston 的无头后端缺 png/cairo/jpeg 三个动态库符号,须预加载)
    (cd /tmp && env -i HOME="$HOME" USER="$USER" PATH=/usr/bin:/bin \
       XDG_RUNTIME_DIR="$XDG_RUNTIME_DIR" \
       LD_PRELOAD=/usr/lib/aarch64-linux-gnu/libpng16.so.16:/usr/lib/aarch64-linux-gnu/libcairo.so.2:/usr/lib/aarch64-linux-gnu/libjpeg.so \
       setsid nohup weston --backend=headless-backend.so --socket=wltour-smoke \
       --idle-time=0 --width=1280 --height=900 >/tmp/weston-smoke.log 2>&1 </dev/null &)
    # 2) 冒烟(默认测 http://127.0.0.1:8001/,可传别的地址)
    env -i HOME="$HOME" USER="$USER" PATH=/usr/bin:/bin \
       XDG_RUNTIME_DIR="$XDG_RUNTIME_DIR" WAYLAND_DISPLAY=wltour-smoke GDK_BACKEND=wayland \
       timeout 80 /usr/bin/python3 tests/tour_page_smoke.py
    # 3) 收尾: kill 掉带 --socket=wltour-smoke 的 weston(用 pgrep -a weston 找 pid;
    #    勿用 pkill -f,会匹配到自己所在的 shell)

用法: 见上。退出码 0=全部通过。"""
import json
import os
import sys

import gi
gi.require_version("Gtk", "3.0")
gi.require_version("WebKit2", "4.0")
from gi.repository import GLib, Gtk, WebKit2  # noqa: E402

URL = sys.argv[1] if len(sys.argv) > 1 else "http://127.0.0.1:8001/"
OUT = {}
view = None

# 文档开始就注入: 记录未捕获的 JS 异常与未处理的 Promise 拒绝
HOOK = """
window.__errs = [];
window.addEventListener('error', e => window.__errs.push('Error: ' + (e.message || e) + ' @' + (e.filename || '').split('/').pop() + ':' + (e.lineno || '')));
window.addEventListener('unhandledrejection', e => window.__errs.push('Promise: ' + ((e.reason && (e.reason.message || e.reason)) || e.reason)));
"""


def bail(msg, code=2):
    print(msg)
    sys.stdout.flush()
    os._exit(code)                          # 绕开离屏 WebView 销毁时的段错误噪声


def js(code, cb):
    def done(wv, res):
        try:
            val = wv.run_javascript_finish(res).get_js_value()
            cb(val.to_string() if val else "null")
        except Exception as e:                            # noqa: BLE001
            cb(json.dumps({"__js_error": f"{type(e).__name__}: {e}"}))
    view.run_javascript(code, None, done)


def keep(step, nxt, delay=300):
    def got(s):
        try:
            OUT[step] = json.loads(s)
        except ValueError:
            OUT[step] = {"__bad_json": s[:300]}
        if nxt:
            GLib.timeout_add(delay, nxt)
        else:
            verdict()
    return got


def on_load(v, event):
    if event == WebKit2.LoadEvent.FINISHED:
        GLib.timeout_add(7000, step1)      # 等页面异步初始化(配置/前置检查/轮询)


def step1():
    js("""(function(){
      const b = document.querySelector('.tab[data-tab="tour"]'); if (b) b.click();
      return JSON.stringify({ errs: window.__errs, hasTab: !!b,
        fns: ['tuActive','tuRenderStatus','tuRefresh','tuInit','tuStart','tuResume','tuPoll','tuLock','tuDefaultRoute']
              .map(f => typeof window[f]) });
    })()""", keep("step1", step2, 2500))
    return False


def step2():
    js("""(function(){
      const t = id => document.getElementById(id).textContent.trim();
      return JSON.stringify({ errs: window.__errs,
        panelActive: document.getElementById('tab-tour').classList.contains('active'),
        state: t('tuState'), robot: t('tuRobot'), chassis: t('tuChassis'),
        steps: document.querySelectorAll('#tuTimeline .tu-step').length,
        flowOpts: [...document.getElementById('tuFlowSel').options].map(o => o.value),
        poseCells: document.querySelectorAll('#tuPoseGrid .tu-pose').length,
        ready: t('tuFlowReady'),
        lockTotal: document.querySelectorAll('#tab-tour .tu-lock').length,
        pauseBox: document.getElementById('tuPauseBox').style.display });
    })()""", keep("step2", step3))
    return False


def step3():
    # 假数据: 暂停态 / 运行态渲染(只动浏览器内存, 不向后端发任何请求), 最后还原成真实状态
    js("""(function(){
      const real = tuLast, $ = id => document.getElementById(id);
      tuRenderStatus({ state: 'paused', step: 'flow', paused_step: 'flow',
        paused_reason: '测试: 流水线异常停线', resume_actions: ['rerun_flow', 'skip_station', 'terminate'],
        round: 1, idx: 2, station: '001', stations_n: 7, rounds: 1, stations_done: 0,
        step_elapsed_s: null, elapsed_s: 83.4,
        step_marks: { depart_pose: 'done', drive: 'done', arrive_check: 'skip', arrive_pose: 'done', flow: 'fail' },
        arms: { armleft: 'failed', armright: 'ok' },
        flow: { running: false, rounds_done: 0, failed: 'x' }, active_flow: '流水线4', t0: 1,
        log: ['[10:00:00] a', '[10:00:01] b'],
        recent: [{ '时间': '10:00:00', '圈': 1, '序号': 2, '点位': '001', '阶段': '行驶', '开始': '', '结束': '',
                   '耗时s': 12.3, '结果': '完成', '备注': 'action=17 <x>' }],
        last_error: '', log_file: 'tour_x.csv', conn: { robot: true, chassis: true } });
      const paused = { pauseBox: $('tuPauseBox').style.display,
        actions: [...$('tuActions').children].map(b => b.textContent + '|' + b.className),
        state: $('tuState').textContent, step: $('tuStep').textContent, arms: $('tuArms').textContent,
        startDisabled: $('tuStart').disabled, pauseDisabled: $('tuPause').disabled, termDisabled: $('tuTerminate').disabled,
        locked: [...document.querySelectorAll('#tab-tour .tu-lock')].filter(e => e.disabled).length,
        locks: document.querySelectorAll('#tab-tour .tu-lock').length,
        timeline: [...document.querySelectorAll('#tuTimeline .tu-step')].map(e => e.className.replace('tu-step', '').trim() || '-'),
        liveRows: document.querySelectorAll('#tuLive tr').length,
        liveEsc: $('tuLive').innerHTML.includes('&lt;x&gt;') };
      tuRenderStatus(real);
      const after = { state: $('tuState').textContent, pauseBox: $('tuPauseBox').style.display,
                      startDisabled: $('tuStart').disabled };
      tuRenderStatus(Object.assign({}, real, { state: 'running', step: 'drive', paused_step: null, resume_actions: [],
        step_elapsed_s: 12.3, elapsed_s: 40, step_marks: { depart_pose: 'done', drive: 'cur' }, arms: { armleft: 'ok', armright: 'ok' },
        flow: { running: true, rounds_done: 1, arms: { armleft: 'A1_transfer', armright: 'wait_filled' } } }));
      const running = { state: $('tuState').textContent, step: $('tuStep').textContent,
                        pauseDisabled: $('tuPause').disabled, startDisabled: $('tuStart').disabled,
                        termDisabled: $('tuTerminate').disabled };
      tuRenderStatus(real);
      return JSON.stringify({ paused, after, running, errs: window.__errs });
    })()""", keep("step3", step4))
    return False


def step4():
    # 假配置: 路线表 / 姿态格 / 默认路线生成 / 设置回读(同样只在内存里), 最后还原
    js("""(function(){
      const saved = tuCfg;
      tuCfg = { stations: [
          { name: '000', x: 0, y: -7.5, yaw: 3.14, turn: true, work: false, source: 'poi' },
          { name: '001', x: 2.9, y: -7.5, yaw: 3.14, turn: true, work: true, source: 'poi' },
          { name: '位姿1', x: 1.2, y: -5.4, yaw: null, turn: true, work: true, source: 'pose' }],
        poses: { arrive: { armleft: { joints_deg: [1, 2, 3, 4, 5, 6, 7], created: '2026-12-01 10:00:00' }, armright: null },
                 leave: { armleft: null, armright: { joints_deg: [-1, -2, -3, -4, -5, -6, -7], created: '2026-12-01 10:05:00' } } },
        settings: { rounds: 2, flow_rounds: 4, arm_order: 'left_first', leg_timeout_s: 120,
                    arrive_tol_m: 0.08, arrive_tol_deg: 10, arrive_retries: 2 } };
      tuFillSettings(); tuRenderRoute(); tuRenderPoses();
      const $ = id => document.getElementById(id);
      const rows = [...document.querySelectorAll('#tuRoute tr')].slice(1).map(tr =>
        [...tr.cells].slice(0, 3).map(c => c.textContent.trim()).join(' | ')
        + ' work=' + tr.cells[3].querySelector('input').checked
        + ' btns=' + [...tr.cells[5].children].map(b => b.textContent + (b.disabled ? '(禁)' : '')).join(''));
      const cells = [...document.querySelectorAll('#tuPoseGrid .tu-pose')].map(c =>
        (c.classList.contains('empty') ? 'empty' : 'set') + ':' + c.querySelectorAll('button').length);
      const dr = tuDefaultRoute([{ id: 'b', metadata: { display_name: '005' }, pose: { x: 14, y: -7.5, yaw: 0 } },
                                { id: 'a', metadata: { display_name: '000' }, pose: { x: 0, y: -7.5, yaw: 3 } },
                                { id: 'c', metadata: { display_name: '002' }, pose: { x: 6, y: -7.5, yaw: 3 } },
                                { id: 'd', metadata: { display_name: 'up1' }, pose: { x: 1, y: -5, yaw: 0 } }]);
      const form = [$('tuRounds').value, $('tuFlowRounds').value, $('tuArmOrder').value, $('tuLegTimeout').value,
                    $('tuArriveTol').value, $('tuArriveTolDeg').value, $('tuArriveRetries').value].join(',');
      const s = tuSettingsFromForm();
      tuCfg = saved; tuFillSettings(); tuRenderRoute(); tuRenderPoses();
      return JSON.stringify({ rows, cells, dr: dr.map(s => s.name + (s.work ? '' : '(停靠)')), form,
        parsed: [s.rounds, s.flow_rounds, s.arm_order, s.leg_timeout_s, s.arrive_tol_m, s.arrive_tol_deg, s.arrive_retries],
        errs: window.__errs });
    })()""", keep("step4", step5))
    return False


# 星标顺序照抄现场底盘返回的顺序(第一项就是 000)。"星标入队"曾因为"先刷新列表、
# 再读下拉框"而选中被重置回第一项 → 选谁都入队 000(2026-12-01 用户实测)。
STEP5_JS = """(async () => {
  window.__fakePois = [
    { id: 'a', metadata: { display_name: '000' }, pose: { x: 0.08, y: -0.01, yaw: 0 } },
    { id: 'b', metadata: { display_name: '002' }, pose: { x: 5.85, y: -1.8, yaw: 3.14 } },
    { id: 'c', metadata: { display_name: 'up4' }, pose: { x: 11.55, y: 0.03, yaw: 0 } },
    { id: 'd', metadata: { display_name: 'up1' }, pose: { x: 2.99, y: 0.03, yaw: 0 } },
    { id: 'e', metadata: { display_name: '005' }, pose: { x: 14.49, y: -1.69, yaw: 3.14 } },
    { id: 'f', metadata: { display_name: '004' }, pose: { x: 11.53, y: -1.69, yaw: 3.14 } },
    { id: 'g', metadata: { display_name: '001' }, pose: { x: 3.0, y: -1.77, yaw: 3.14 } },
    { id: 'h', metadata: { display_name: '003' }, pose: { x: 8.64, y: -1.79, yaw: 3.14 } }];
  const out = {};
  const realPois = API.chPois, realSave = tuSave, realCfg = tuCfg, saved = [];
  try {
    API.chPois = async () => ({ pois: window.__fakePois });      // 假星标列表(只读接口的替身)
    tuSave = async patch => { saved.push(JSON.parse(JSON.stringify(patch))); return true; };   // 保存走内存桩: 不发 POST
    tuCfg = { stations: [{ name: '000', x: 0.08, y: -0.01, yaw: 0, turn: true, work: false, source: 'poi' }],
              poses: realCfg.poses, settings: realCfg.settings };
    const sel = document.getElementById('tuPoiSel');
    await tuLoadPois();
    out.first = sel.options[0].dataset.name;
    const pick = n => { sel.selectedIndex = [...sel.options].findIndex(o => o.dataset.name === n); };
    for (const n of ['003', '001', 'up4']) { pick(n); await tuRouteAddPoi(); }
    out.stations = saved.map(p => p.stations.map(s => s.name + (s.work ? '' : '(停靠)')).join('→'));
    out.last = saved.length ? saved[saved.length - 1].stations.slice(1) : null;
    out.selAfter = sel.options[sel.selectedIndex].dataset.name;
  } catch (e) { out.exc = String((e && (e.stack || e.message)) || e); }
  finally { API.chPois = realPois; tuSave = realSave; tuCfg = realCfg; tuLoadPois(); tuRenderRoute(); }
  window.__smoke5 = JSON.stringify(out);
})();"""


def step5():
    # "星标入队"点击路径(异步): 先发起,稍后再取结果
    js(STEP5_JS, lambda _s: GLib.timeout_add(
        1500, lambda: js("window.__smoke5 || 'null'", keep("step5", None))))
    return False


def verdict():
    s1, s2 = OUT.get("step1", {}), OUT.get("step2", {})
    s3, s4 = OUT.get("step3", {}), OUT.get("step4", {})
    p, a, r = s3.get("paused", {}), s3.get("after", {}), s3.get("running", {})
    checks = [
        ("页面加载/切换/演练全程无 JS 运行时错误",
         s1.get("errs") == [] and s3.get("errs") == [] and s4.get("errs") == []),
        ("协作段 9 个函数都已定义", len(s1.get("fns", [])) == 9 and set(s1.get("fns", [])) == {"function"}),
        ("协作面板可切换, 步进条 6 步, 姿态格 4 个",
         s1.get("hasTab") and s2.get("panelActive") and s2.get("steps") == 6 and s2.get("poseCells") == 4),
        ("连接徽标与状态初始值正确", s2.get("state") == "未运行" and s2.get("robot") and s2.get("chassis")
         and s2.get("flowOpts") and len(s2.get("flowOpts", [])) >= 1),
        ("暂停态: 恢复按钮 3 个且配置控件全部锁定",
         p.get("pauseBox") == "" and len(p.get("actions", [])) == 3 and p.get("locks", 0) > 0
         and p.get("locked") == p.get("locks") and p.get("startDisabled") and not p.get("termDisabled")
         and p.get("timeline") == ["done", "done", "skip", "done", "fail paused", "-"]),
        ("暂停态实时表渲染且备注做了转义", p.get("liveRows") == 2 and p.get("liveEsc")),
        ("还原后回到真实状态且可编辑", a.get("pauseBox") == "none" and a.get("startDisabled") is False),
        ("运行态: 可 ⏸/■、不可 ▶", r.get("state") == "运行中" and not r.get("pauseDisabled")
         and r.get("startDisabled") and not r.get("termDisabled")),
        ("路线表 3 行, 首尾排序按钮禁用, 复选框取值正确",
         s4.get("rows") == ["1 | 000 | 0.00, -7.50 ↣ 180° work=false btns=▲(禁)▼✖",
                            "2 | 001 | 2.90, -7.50 ↣ 180° work=true btns=▲▼✖",
                            "3 | 位姿1 | 1.20, -5.40 work=true btns=▲▼(禁)✖"]),
        ("姿态格: 已记录 2 格 / 空 2 格, 每格 3 个按钮",
         s4.get("cells") == ["set:3", "empty:3", "empty:3", "set:3"]),
        ("默认路线: 数字星标按数值排序, 0 号只停靠且首尾各一次, 非 数字名排除",
         s4.get("dr") == ["000(停靠)", "002", "005", "000(停靠)"]),
        ("设置回填与回读一致(cm→m 换算正确)",
         s4.get("form") == "2,4,left_first,120,8,10,2"
         and s4.get("parsed") == [2, 4, "left_first", 120, 0.08, 10, 2]),
    ]
    s5 = OUT.get("step5", {})
    last = s5.get("last") or []
    checks.append((
        "星标入队: 选谁入队谁(下拉第一项是 000 也不受影响), 逐次入队顺序正确, 刷新后选中项保留",
        s5.get("first") == "000" and "exc" not in s5
        and s5.get("stations") == ["000(停靠)→003", "000(停靠)→003→001",
                                   "000(停靠)→003→001→up4"]
        and [s.get("name") for s in last] == ["003", "001", "up4"]
        and all(s.get("work") is True and s.get("turn") is True and s.get("source") == "poi"
                for s in last)
        and len(last) == 3 and abs(last[0]["x"] - 8.64) < 0.01
        and abs(last[1]["y"] + 1.77) < 0.01 and last[2]["yaw"] == 0
        and s5.get("selAfter") == "up4"))
    if "exc" in s5:
        print("     星标入队脚本异常:", s5["exc"])
    n_ok = 0
    for name, ok in checks:
        n_ok += bool(ok)
        print(f"[{'PASS' if ok else 'FAIL'}] {name}")
        if not ok:
            print("     ", {k: v for k, v in OUT.items() if isinstance(v, dict) and any(
                key in json.dumps(v, ensure_ascii=False) for key in ("errs", "__js_error", "__bad_json"))}
                  if "JS 运行时" in name else "")
    bad = {k: v for k, v in OUT.items() if isinstance(v, dict) and ("__js_error" in v or "__bad_json" in v)}
    if bad:
        print("     脚本执行异常:", bad)
    print(f"\n==== {n_ok}/{len(checks)} 通过 ====")
    sys.stdout.flush()                      # os._exit 不刷缓冲,先手动刷
    os._exit(0 if n_ok == len(checks) else 1)


Gtk.init([])
cm = WebKit2.UserContentManager()
cm.add_script(WebKit2.UserScript.new(
    HOOK, WebKit2.UserContentInjectedFrames.TOP_FRAME,
    WebKit2.UserScriptInjectionTime.START, None, None))
view = WebKit2.WebView.new_with_user_content_manager(cm)
view.connect("load-changed", on_load)
win = Gtk.OffscreenWindow()
win.add(view)
win.show_all()
GLib.timeout_add(45000, lambda: bail("SMOKE TIMEOUT: 页面 45s 内没跑完"))
view.load_uri(URL)
Gtk.main()
