#!/usr/bin/env python3
"""底盘页「自动重定位」+ 协作页「到站重定位」前端逻辑回归:把 app.js 里的相关代码
截出来,在 node 里用桩页面真跑。

只编译不执行抓不到运行时错误(这些逻辑写在 click 回调 / 轮询回调里,语法对也可能
一跑就炸)。做法:桩掉 document/API/toast/时钟,逐个出口断言结果行文字、提示、按钮状态。
  • 重定位段:🔄 按钮只负责下发;进度/结果由底盘页每秒轮询状态接口渲染
  • 协作页:步进条、站名下拉、设置项读写
  • 地图:可信区域(橙色虚线框)的绘制
node 本机没有全局安装,用 VS Code / Cursor 远程 server 自带的那个。
运行: python3 tests/test_reloc_front.py
"""
import glob
import os
import re
import shutil
import subprocess
import sys
from pathlib import Path

APP_JS = Path(__file__).resolve().parents[1] / "static" / "app.js"
INDEX_HTML = APP_JS.with_name("index.html")


def find_node():
    c = [shutil.which("node")]
    home = os.path.expanduser("~")
    for pat in ("~/.vscode-server/cli/servers/Stable-*/server/node",
                "~/.vscode-server/cli/servers/*/server/node",
                "~/.cursor-server/bin/*/*/node", "~/.cursor-server/bin/*/node",
                "~/.vscode-server/bin/*/node"):
        c += sorted(glob.glob(os.path.expanduser(pat)), key=os.path.getmtime, reverse=True)
    for p in c:
        if p and os.path.isfile(p) and os.access(p, os.X_OK):
            return p
    return None


def _block(src: str, begin: str, end: str) -> str:
    """app.js 里 [begin, end) 之间的代码(按注释/语句锚点切,不按行号)。"""
    i0, i1 = src.find(begin), src.find(end, src.find(begin))
    if i0 < 0 or i1 < i0:
        raise SystemExit(f"app.js 里找不到代码段标记: {begin!r} … {end!r}")
    return src[i0:i1]


RELOC_BEGIN = "// ---- 自动重定位(RecoverLocalizationAction,12-02)"
RELOC_END = "document.getElementById('btnChMapSave').addEventListener"
TOUR_BEGIN = "// ===== 底盘流水线协作"
# 协作页要用到的函数(都在 tour 段里,函数体以顶格 } 结束)
TOUR_FNS = ("tuSteps", "tuFillReloc", "tuFillSettings", "tuSettingsFromForm", "tuSettingsChanged")
TOUR_CONSTS = ("TU_STEPS", "TU_STEP_CN", "TU_ACTIONS")


def _fn(src: str, name: str, where: str) -> str:
    m = re.search(r"^function " + name + r"\([\s\S]*?^\}\n", src[src.find(where):], re.M)
    if not m:
        raise SystemExit(f"app.js 协作段里找不到函数 {name}(改名要同步改本测试)")
    return m.group(0)


def _const(src: str, name: str, where: str) -> str:
    part = src[src.find(where):]
    m = re.search(r"^const " + name + r" = [\s\S]*?;\n", part, re.M)
    if not m:
        raise SystemExit(f"app.js 协作段里找不到常量 {name}(改名要同步改本测试)")
    return m.group(0)


HARNESS = r"""
// 由 tests/test_reloc_front.py 拼接执行:桩环境 + app.js 的重定位段 / 协作页函数 + 场景
const fs = require('fs'), assert = require('assert');
const src = fs.readFileSync(process.argv[1], 'utf8');     // 只用来取 ACTION_NAME 等零散常量

// ---- 桩:时钟 ----
let __now = 1700000000000;                 // 固定"现在"(毫秒),个别用例再拨动
Date.now = () => __now;

// ---- 桩:页面 ----
const REG = {};
function mkEl(id, tag) {
  const el = { id, tag, children: [], textContent: '', disabled: false, checked: false,
               className: '', style: {}, _l: {}, _v: '', _html: '' };
  el.appendChild = c => { el.children.push(c); return c; };
  Object.defineProperty(el, 'innerHTML', {                 // 置空时要清掉子节点
    get() { return el._html; },
    set(v) { el._html = v; if (v === '') el.children = []; } });
  if (tag === 'select') {                                    // select 的 value 只能是已有选项
    el._v = '';
    Object.defineProperty(el, 'value', {
      get() { return el._v; },
      set(v) { el._v = el.children.some(o => o.value === v) ? v : ''; } });
  } else {
    el.value = '';
  }
  el.addEventListener = (ev, fn) => { el._l[ev] = fn; };
  el.classList = { contains: () => CONNECTED, add() {}, remove() {}, toggle() {} };
  REG[id] = el;
  return el;
}
for (const id of ['btnChRelocalize', 'chRelocLine', 'chRelocArea', 'chRelocTimeout',
                  'tuRelocHalf', 'tuRelocTimeout', 'tuRounds', 'tuFlowRounds', 'tuArmOrder',
                  'tuLegTimeout', 'tuArriveTol', 'tuArriveTolDeg', 'tuArriveRetries',
                  'tuNavMode', 'tuSpeedRatio', 'tuSlowDist', 'tuSlowSpeed', 'tuSlowDown',
                  'chNavMode', 'chSpeedRatio', 'chSlowDown', 'chSlowDist', 'chSlowSpeed'])
  mkEl(id, 'input');
for (const id of ['chNavMode', 'chSpeedRatio', 'chSlowDown', 'chSlowDist', 'chSlowSpeed'])
  REG[id].value = id === 'chSlowDown' ? '' : '1';
const chWorldToPx = (x, y) => [x, y];                       // 地图层:世界坐标→像素(恒等)
for (const id of ['chRelocMode', 'tuRelocStation']) mkEl(id, 'select');
for (const [v, t] of [['still', '静止不动'], ['rotate', '原地旋转(本机不转)']])
  REG.chRelocMode.appendChild({ value: v, textContent: t });
REG.chRelocMode.value = 'still';
REG.chRelocArea.value = '2';
REG.chRelocTimeout.value = '20';
let CONNECTED = true, patrolRunning = false, CONFIRM = true;
const $chStatus = { classList: { contains: () => CONNECTED } };
const document = { getElementById: (id) => REG[id], createElement: (tag) => mkEl('tmp', tag) };
const toasts = [], confirms = [], calls = { reloc: [], art: 0, save: [] };
const toast = (msg, type) => toasts.push([msg, type]);
const confirm = (msg) => { confirms.push(msg); return CONFIRM; };
const store = {};
const localStorage = { setItem: (k, v) => { store[k] = v; }, getItem: k => store[k] };
const API = {
  chRelocalize: async (...a) => { calls.reloc.push(a); if (POST_ERR) throw new Error(POST_ERR); return { ok: true, started: true }; },
  chArtifacts: async () => { calls.art++; return { tracks: [] }; },
};
let POST_ERR = '';
let tuCfg = null, chArtifacts = null;
const tuEl = (id) => document.getElementById(id);
const tuRoute = () => (tuCfg && tuCfg.stations) || [];
const tuActive = () => false;
const tuSave = async (patch) => { calls.save.push(JSON.parse(JSON.stringify(patch))); return true; };
let tuRenderRouteCalls = 0;

@@RELOC@@
@@TOUR@@

// ============================ 场景 ============================
let failed = 0;
async function run(name, o, verify) {
  toasts.length = confirms.length = calls.reloc.length = calls.save.length = 0;
  calls.art = 0; POST_ERR = '';
  CONNECTED = o.connected ?? true; patrolRunning = !!o.patrol; CONFIRM = o.confirm ?? true;
  __now = 1700000000000;
  REG.chRelocMode.value = o.mode || 'still';
  REG.chRelocArea.value = o.area ?? '2';
  REG.chRelocTimeout.value = o.timeout ?? '20';
  REG.chRelocLine.textContent = '占位';
  REG.btnChRelocalize.disabled = false;
  chRelocSeen = '';                                         // 每个场景都从"没回显过"开始
  let err = '';
  try { await verify(); console.log('[PASS] ' + name); }
  catch (e) { failed++; console.log('[FAIL] ' + name + '  → ' + String(e.message).split('\n')[0]
            + '\n        结果行: ' + REG.chRelocLine.textContent); }
}
const line = () => REG.chRelocLine.textContent;
const last = () => toasts[toasts.length - 1] || [];
const render = (s) => eval('renderRelocStatus')(s);
const click = () => REG.btnChRelocalize._l.click();
const T0 = 1699999900;                                   // 一次重定位的开始时刻(秒)
const okRun = (over) => ({ running: false, action_id: 22, source: '手动', t0: T0, seconds: 0.7,
                           ok: true, reason: '', timed_out: false, lost: false,
                           quality_before: 63, quality_after: 67, shift_cm: 0.4, dyaw_deg: 0.1, ...over });

(async () => {
  // ---- 底盘页:状态渲染 ----
  await run('N1 还没发起过: 结果行不动、按钮可点', {}, async () => {
    render({ running: false, action_id: null, seconds: 0, task_alive: false });
    assert.strictEqual(line(), '占位'); assert.strictEqual(REG.btnChRelocalize.disabled, false);
  });
  await run('N2 进行中: 显示来源/秒数/阶段, 按钮禁用(防连点)', {}, async () => {
    render({ running: true, action_id: 22, source: '协作到站', t0: __now / 1000 - 3, seconds: 3,
             timeout_s: 20, stage: '' });
    assert(line().startsWith('⏳ [协作到站] 自动重定位进行中 3s'), line());
    assert(line().includes('⏹ 取消动作'), line());
    assert.strictEqual(REG.btnChRelocalize.disabled, true);
  });
  await run('N3 刚结束的成功: 成功行 + 定位质量前后 + 位置修正, 弹一次提示, 按钮恢复', {}, async () => {
    render(okRun({ t0: __now / 1000 - 2 }));                 // 2 秒前开始, 0.7s 结束 → 刚结束
    assert.strictEqual(line(), '✅ 重定位成功 · 用时 0.7s · 定位质量 63→67(0~100) · 位置修正 0.4cm / 0.1°');
    assert.deepStrictEqual(last(), ['重定位成功', 'success']);
    assert.strictEqual(REG.btnChRelocalize.disabled, false);
    const n = toasts.length;
    render(okRun({ t0: __now / 1000 - 2 }));                 // 每秒轮询再来 → 不重复提示
    assert.strictEqual(toasts.length, n, '同一次结果不该再弹提示');
  });
  await run('N2b 先看到"进行中"、随后同一次结束: 结果必须照常回显并提示(不能被去重吃掉)', {}, async () => {
    render({ running: true, action_id: 22, source: '手动', t0: __now / 1000 - 1, seconds: 1, timeout_s: 20 });
    assert(REG.btnChRelocalize.disabled, '进行中按钮应禁用');
    render(okRun({ t0: __now / 1000 - 1 }));
    assert(line().startsWith('✅ 重定位成功'), line());
    assert.deepStrictEqual(last(), ['重定位成功', 'success']);
    assert.strictEqual(REG.btnChRelocalize.disabled, false);
    render({ running: true, action_id: 23, source: '协作到站', t0: __now / 1000, seconds: 0, timeout_s: 20 });
    assert(line().startsWith('⏳ [协作到站]'), '新一轮进行中要覆盖上一轮的结果行');
  });
  await run('N3 手动来源不加前缀; 协作/到达来源加方括号前缀', {}, async () => {
    render(okRun({ source: '到达 000', t0: __now / 1000 - 2 }));
    assert(line().startsWith('✅ [到达 000] 重定位成功'), line());
  });
  await run('N3b 底盘先报定位异常、重置后重试成功: 结果里如实带一句说明', {}, async () => {
    render(okRun({ reset_done: true, t0: __now / 1000 - 2 }));
    assert.strictEqual(line(), '✅ 重定位成功 · 用时 0.7s · 定位质量 63→67(0~100) · 位置修正 0.4cm / 0.1°(底盘先报定位异常,重置定位状态后重试才成功)');
  });
  await run('N4 超时(底盘做不成,网页替它取消): 说明原因和下一步', {}, async () => {
    render(okRun({ ok: false, timed_out: true, timeout_s: 20, t0: __now / 1000 - 2,
                   reason: '超时: 底盘 20s 内没完成重定位,已取消' }));
    assert(line().startsWith('⏱ 重定位超时: 底盘 20s 内没完成,已取消'), line());
    assert(line().includes('匹配不上') && line().includes('📍 手动重定位'), line());
    assert.deepStrictEqual(last(), ['重定位超时,已取消', 'error']);
  });
  await run('N5 底盘查不到动作(重启过)', {}, async () => {
    render(okRun({ ok: false, lost: true, reason: '底盘查不到该动作(底盘重启过),结果未知', t0: __now / 1000 - 2 }));
    assert(line().startsWith('⚠ 底盘查不到该动作'), line());
    assert.deepStrictEqual(last(), ['重定位结果未知', 'info']);
  });
  await run('N6 被取消(⏹)', {}, async () => {
    render(okRun({ ok: false, reason: '已被取消', t0: __now / 1000 - 2 }));
    assert(line().startsWith('⏹ 重定位已取消 · 0.7s'), line());
    assert.deepStrictEqual(last(), ['重定位已取消', 'info']);
  });
  await run('N7 协作在重定位途中暂停/终止 → 显示随协作取消, 不说成失败', {}, async () => {
    render(okRun({ ok: false, source: '协作到站', reason: '协作已暂停/终止,重定位已取消', t0: __now / 1000 - 2 }));
    assert(line() === '⏸ [协作到站] 协作暂停/终止,重定位随之取消 · 0.7s', line());
    assert.deepStrictEqual(last(), ['重定位已随协作暂停取消', 'info']);
  });
  await run('N8 底盘判失败: 原因照实显示', {}, async () => {
    render(okRun({ ok: false, reason: '底盘判定失败(failed)', t0: __now / 1000 - 2 }));
    assert(line().startsWith('❌ 重定位失败: 底盘判定失败(failed)'), line());
    assert.deepStrictEqual(last(), ['重定位失败', 'error']);
  });
  await run('N9 打开页面/重连时回显的是旧结果: 更新文字但不弹提示', {}, async () => {
    render(okRun({ t0: __now / 1000 - 600 }));               // 10 分钟前的那次
    assert(line().startsWith('✅ 重定位成功'), line());
    assert.strictEqual(toasts.length, 0, '旧结果不该弹提示');
  });
  await run('N10 动作很快(1s 内做完,页面没见过"进行中"): 直接出结果', {}, async () => {
    render(okRun({ t0: __now / 1000 - 1 }));
    assert(line().startsWith('✅ 重定位成功'), line());
    assert.deepStrictEqual(last(), ['重定位成功', 'success']);
  });
  await run('N11 进行中超出预期时长(超时+60s 还没结束): 提示状态可能失效', {}, async () => {
    render({ running: true, action_id: 22, source: '手动', t0: __now / 1000 - 95, seconds: 95, timeout_s: 20 });
    assert(line().includes('⚠ 已超出预期时长'), line());
  });
  await run('N12 老固件没有定位质量 / 算不出修正量: 文字里省略这两项', {}, async () => {
    render(okRun({ quality_before: null, quality_after: null, shift_cm: null, dyaw_deg: null, t0: __now / 1000 - 2 }));
    assert.strictEqual(line(), '✅ 重定位成功 · 用时 0.7s');
  });
  await run('N12 一个有质量一个没有: 缺的显示 ?', {}, async () => {
    render(okRun({ quality_before: null, t0: __now / 1000 - 2 }));
    assert(line().includes('定位质量 ?→67(0~100)'), line());
  });

  // ---- 底盘页:按钮 ----
  await run('C1 底盘未连接: 拒绝, 不发请求', { connected: false }, async () => {
    render({ running: false, action_id: null });
    await click();
    assert.deepStrictEqual(calls.reloc, []); assert.deepStrictEqual(last(), ['底盘未连接', 'error']);
  });
  await run('C2 巡逻运行中: 拒绝', { patrol: true }, async () => {
    render({ running: false, action_id: null });
    await click();
    assert.deepStrictEqual(calls.reloc, []);
    assert.deepStrictEqual(last(), ['巡逻运行中,请先停止巡逻再重定位', 'error']);
  });
  await run('C3 用户在确认框点取消: 什么都不发', { confirm: false }, async () => {
    render({ running: false, action_id: null });
    await click();
    assert.deepStrictEqual(calls.reloc, []); assert.strictEqual(line(), '占位');
  });
  await run('C4 默认(静止, ±2m, 20s): 确认框写明范围, 下发后提示"已下发"', {}, async () => {
    render({ running: false, action_id: null });
    await click();
    assert.deepStrictEqual(calls.reloc, [[false, 20, 2]]);
    assert(confirms[0].includes('当前位置 ±2m') && confirms[0].includes('超时 20s')
           && confirms[0].includes('原地不动'), confirms[0]);
    assert(line().includes('已下发'), line());
    assert.deepStrictEqual(last(), ['已下发自动重定位', 'success']);
  });
  await run('C4 范围填 0 = 全图; 超时/范围钳位(3→5s, 50→30m); 范围清空按 0(全图)', {}, async () => {
    render({ running: false, action_id: null });
    REG.chRelocArea.value = '0'; REG.chRelocTimeout.value = '3';
    await click();
    assert.deepStrictEqual(calls.reloc, [[false, 5, 0]]);
    assert(confirms[0].includes('全图'), confirms[0]);
    REG.chRelocArea.value = '50'; REG.chRelocTimeout.value = '999';
    await click();
    assert.deepStrictEqual(calls.reloc[1], [false, 120, 30]);
    REG.chRelocArea.value = '';
    await click();
    assert.deepStrictEqual(calls.reloc[2], [false, 120, 0]);
  });
  await run('C5 选"原地旋转": 确认框如实说明本机不转', { mode: 'rotate' }, async () => {
    render({ running: false, action_id: null });
    await click();
    assert.deepStrictEqual(calls.reloc, [[true, 20, 2]]);
    assert(confirms[0].includes('本机底盘实测不转'), confirms[0]);
  });
  await run('C6 后端拒绝(如协作进行中/底盘有动作): 原因显示在结果行', {}, async () => {
    render({ running: false, action_id: null });
    POST_ERR = '底盘有动作在跑(MoveTo),先 ⏹ 取消再重定位';
    await click();
    assert.strictEqual(line(), '❌ 下发失败: ' + POST_ERR);
    assert.deepStrictEqual(last(), ['自动重定位失败: ' + POST_ERR, 'error']);
  });
  await run('C7 进行中按钮是禁用的(由状态渲染控制), 结束后恢复', {}, async () => {
    render({ running: true, action_id: 22, source: '手动', t0: __now / 1000 - 1, seconds: 1 });
    assert.strictEqual(REG.btnChRelocalize.disabled, true);
    render(okRun({ t0: __now / 1000 - 2 }));
    assert.strictEqual(REG.btnChRelocalize.disabled, false);
  });

  // ---- 地图:可信区域 ----
  function draw(art) {
    chArtifacts = art;
    const ops = [];
    const ctx = new Proxy({}, { get: (t, k) => (...a) => { ops.push([k, ...a]); } });
    eval('drawChassisArtifacts')(ctx);
    return ops;
  }
  await run('Z1 配了到站重定位: 画橙色虚线框 + 文字"重定位区 000 ±2m"', {}, async () => {
    const ops = draw({ tracks: [], forbidden: [], pois: [],
                       reloc_zone: { name: '000', x: -2, y: -2, width: 4, height: 4, half_m: 2 } });
    const rect = ops.find(o => o[0] === 'strokeRect');
    assert(rect && rect.slice(1).join() === '-2,-2,4,4', JSON.stringify(ops.filter(o => o[0] === 'strokeRect')));
    assert(ops.some(o => o[0] === 'setLineDash' && o[1].join() === '6,4'), '应为虚线');
    const txt = ops.filter(o => o[0] === 'fillText').map(o => o[1]).join('|');
    assert(txt.includes('重定位区 000 ±2m'), txt);
    assert(ops.filter(o => o[0] === 'save').length === 1 && ops.filter(o => o[0] === 'restore').length === 1,
           'save/restore 要成对,别把虚线设置漏给后面的图层');
  });
  await run('Z2 没配 / 全图模式(没有边框): 不画框', {}, async () => {
    assert(!draw({ tracks: [], forbidden: [], pois: [] }).some(o => o[0] === 'strokeRect'));
    assert(!draw({ tracks: [], forbidden: [], pois: [], reloc_zone: { name: '000', width: null } })
      .some(o => o[0] === 'strokeRect'));
  });

  // ---- 协作页 ----
  const S = (over) => ({ rounds: 1, flow_rounds: 1, arm_order: 'both', nav_mode: 0, speed_ratio: 1,
                        slowdown: false, slow_dist: 0.5, slow_speed: 0.2, leg_timeout_s: 300,
                        arrive_tol_m: 0.05, arrive_tol_deg: 5, arrive_retries: 1,
                        reloc_half_m: 2, reloc_timeout_s: 20, ...over });
  const ST = [{ name: '000', x: 0, y: 0 }, { name: '001', x: 2.99, y: -1.81 }, { name: '000', x: 0, y: 0 }];
  await run('T1 步进条: 设了到站重定位才有"重定位"格, 且紧跟在"行驶"之后', {}, async () => {
    tuCfg = { stations: ST, settings: S({ reloc_station: '000' }) };
    assert.deepStrictEqual(eval('tuSteps')().map(e => e[0]),
      ['depart_pose', 'drive', 'relocalize', 'arrive_check', 'arrive_pose', 'flow', 'leave_pose']);
    tuCfg = { stations: ST, settings: S({ reloc_station: '' }) };
    assert.deepStrictEqual(eval('tuSteps')().map(e => e[0]),
      ['depart_pose', 'drive', 'arrive_check', 'arrive_pose', 'flow', 'leave_pose']);
    tuCfg = null;
    assert(!eval('tuSteps')().some(e => e[0] === 'relocalize'));
  });
  await run('T2 站名下拉: 关 + 路线里的站(重名去重), 选中已保存的站', {}, async () => {
    tuCfg = { stations: ST, settings: S({ reloc_station: '001' }) };
    eval('tuFillReloc')();
    const sel = REG.tuRelocStation;
    assert.deepStrictEqual(sel.children.map(o => o.textContent), ['关 — 不做', '到 000 时', '到 001 时']);
    assert.strictEqual(sel.value, '001');
  });
  await run('T2 已保存的站被移出路线: 如实标"已不在路线里"并保持选中, 不悄悄清掉', {}, async () => {
    tuCfg = { stations: ST.slice(1), settings: S({ reloc_station: '009' }) };
    eval('tuFillReloc')();
    const sel = REG.tuRelocStation;
    assert.strictEqual(sel.children[sel.children.length - 1].textContent, '到 009 时(已不在路线里)');
    assert.strictEqual(sel.value, '009');
  });
  await run('T2 路线为空 / 没保存站名: 选"关"', {}, async () => {
    tuCfg = { stations: [], settings: S({}) };
    eval('tuFillReloc')();
    assert.strictEqual(REG.tuRelocStation.children[0].textContent, '关 — (路线为空)');
    assert.strictEqual(REG.tuRelocStation.value, '');
    tuCfg = { stations: ST, settings: S({}) };
    eval('tuFillReloc')();
    assert.strictEqual(REG.tuRelocStation.value, '');
  });
  await run('T3 设置读取: 半边长/超时按保存值填; 站名下拉在渲染路线时重建', {}, async () => {
    tuCfg = { stations: ST, settings: S({ reloc_station: '000', reloc_half_m: 3.5, reloc_timeout_s: 9 }) };
    for (const [k, v] of Object.entries({ tuRounds: 1, tuFlowRounds: 1, tuArmOrder: 'both', tuLegTimeout: 300,
                                          tuArriveTol: 5, tuArriveTolDeg: 5, tuArriveRetries: 1 }))
      REG[k].value = String(v);
    eval('tuFillSettings')();
    assert.strictEqual(REG.tuRelocHalf.value, 3.5); assert.strictEqual(REG.tuRelocTimeout.value, 9);
    eval('tuFillReloc')();
    assert.strictEqual(REG.tuRelocStation.value, '000');
  });
  await run('T4 设置保存: 三个重定位项随表单一起提交, 钳位与后端一致', {}, async () => {
    tuCfg = { stations: ST, settings: S({ reloc_station: '000' }) };
    eval('tuFillReloc')();
    REG.tuRelocStation.value = '000'; REG.tuRelocHalf.value = '99'; REG.tuRelocTimeout.value = '1';
    const f = eval('tuSettingsFromForm')();
    assert.deepStrictEqual([f.reloc_station, f.reloc_half_m, f.reloc_timeout_s], ['000', 10, 5]);
    REG.tuRelocHalf.value = ''; REG.tuRelocTimeout.value = '999';
    const g = eval('tuSettingsFromForm')();
    assert.deepStrictEqual([g.reloc_station, g.reloc_half_m, g.reloc_timeout_s], ['000', 2, 120], '清空=默认 2m');
    REG.tuRelocHalf.value = '0'; REG.tuRelocStation.value = '';
    const h = eval('tuSettingsFromForm')();
    assert.deepStrictEqual([h.reloc_station, h.reloc_half_m], ['', 0], '填 0 = 全图, 关 = 空串');
    assert('reloc_station' in f && 'reloc_half_m' in f && 'reloc_timeout_s' in f, '缺键会让后端存不下?');
    // 键集合必须都是后端认识的设置项(多一个未知键, 整个协作设置都存不了)
    const known = ['rounds', 'flow_rounds', 'arm_order', 'nav_mode', 'speed_ratio', 'slowdown', 'slow_dist',
                   'slow_speed', 'leg_timeout_s', 'arrive_tol_m', 'arrive_tol_deg', 'arrive_retries'];
    assert.deepStrictEqual(Object.keys(f).sort(), [...known, 'reloc_station', 'reloc_half_m', 'reloc_timeout_s'].sort());
  });
  await run('T5 改了设置: 保存, 保存完成后重取地图工件(可信区域橙框跟着动)', {}, async () => {
    tuCfg = { stations: ST, settings: S({ reloc_station: '000' }) };
    eval('tuFillReloc')();
    chArtifacts = { tracks: [] };
    REG.tuRelocStation.value = '001';
    eval('tuSettingsChanged')();
    assert.deepStrictEqual(calls.save[0].settings.reloc_station, '001');
    await Promise.resolve(); await Promise.resolve();         // 等"保存完成后"的重取
    assert.strictEqual(calls.art, 1, '底盘页已连着(有工件)→ 该重取');
    chArtifacts = null;
    eval('tuSettingsChanged')();
    await Promise.resolve(); await Promise.resolve();
    assert.strictEqual(calls.art, 1, '底盘页没连 → 不必重取');
  });
  await run('T6 暂停按钮「跳过重定位继续」已登记, 带确认语', {}, async () => {
    const d = eval('TU_ACTIONS').skip_reloc;
    assert(d && d.t === '⏭ 跳过重定位继续' && /未经纠偏/.test(d.q), d);
    assert.deepStrictEqual(eval('TU_STEP_CN').relocalize, '重定位');
  });

  console.log(failed ? `前端回归有 ${failed} 例失败` : '前端回归 ALL PASS');
  process.exit(failed ? 1 : 0);
})().catch(e => { console.log('[FAIL] 场景脚本自身异常: ' + (e.stack || e)); process.exit(1); });
"""


def main():
    node = find_node()
    if not node:
        print("!! 找不到 node(全局/VS Code/Cursor server 自带的都没有),没法真跑前端逻辑")
        return 2
    src = APP_JS.read_text(encoding="utf-8")
    html = INDEX_HTML.read_text(encoding="utf-8")
    # 桩 DOM 测不出"页面上没有这个元素":引用到的 id 必须都在 index.html 里
    reloc = _block(src, RELOC_BEGIN, RELOC_END)
    tour = "".join(_const(src, n, TOUR_BEGIN) + "\n" for n in TOUR_CONSTS) + "\n" + \
        "".join(_fn(src, n, TOUR_BEGIN) + "\n" for n in TOUR_FNS)
    draw = _fn(src, "drawChassisArtifacts", "// 底盘工件层")
    used = sorted(set(re.findall(r"getElementById\('([^']+)'\)", reloc + tour + draw))
                  | set(re.findall(r"tuEl\('([^']+)'\)", tour)))
    missing = [i for i in used if not re.search(r'id="' + re.escape(i) + r'"', html)]
    if missing:
        print(f"[FAIL] 页面缺少元素: {missing}(index.html 与 app.js 不同步,点击即报错)")
        return 1
    print(f"[PASS] 重定位相关代码引用的页面元素都在 index.html 里({len(used)} 个)")
    js = HARNESS.replace("@@RELOC@@", reloc).replace("@@TOUR@@", tour + "\n" + draw)
    assert "@@RELOC@@" not in js and "@@TOUR@@" not in js
    proc = subprocess.run([node, "-e", js, str(APP_JS)], capture_output=True, text=True, timeout=120)
    sys.stdout.write(proc.stdout)
    if proc.returncode and not proc.stdout.strip():
        sys.stdout.write(proc.stderr[-2000:])
    return proc.returncode


if __name__ == "__main__":
    sys.exit(main())
