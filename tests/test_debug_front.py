#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""流水线「点位调试」(2026-12-22)前端逻辑回归。

复用 tests/test_two_level_front.py 的迷你 DOM(解析 innerHTML,按钮可以真点),
把 app.js 相关代码段(路点行那段 + 调试栏那段)和 API 定义行原样截出来在 node 里
真跑;调试栏的静态标记从 index.html 原样解析进桩页面。验的是:
  - 旧后端(配置载荷里没有 debug 块): 整条栏不出、路点行不加东西、不轮询
  - 未进调试 / 定标中 / 就绪带 Δ / 不带 Δ / 失败: 按钮出不出、状态文案
  - 路点行「到这」+「实跑」坐标: 左仓/共享段/左右仓尾段/低位/普通动作各自
    data-* 透传, 请求体与后端 flow_debug.goto 的字段一致(arm/action/index/bin/low)
  - 调试栏: 开始(带/不带 PBVS)、重新定标、沿用、停、退出、点动(平移/旋转)的请求体
  - 轮询: 形态变了才重画;会话自动失效的原因只提示一次;没有会话时 5 秒一拍
  - 覆盖确认框: 调试中说明已扣 Δ;没进调试但本臂会做 PBVS 时提醒
自带改坏对照: DBG_FRONT_MUTANT=1..4 分别把 请求体丢 low / 未就绪也出按钮 /
旧后端不隐藏 / 高亮常开 改坏,对应用例必须红。
node 本机没有全局安装,用 VS Code / Cursor 远程 server 自带的那个。
用法: python3 tests/test_debug_front.py [app.js 路径 [index.html 路径]](缺省=线上文件)"""
import json
import os
import re
import subprocess
import sys
from pathlib import Path

WEB = Path(__file__).resolve().parents[1]
APP_JS = Path(sys.argv[1]) if len(sys.argv) > 1 else WEB / "static" / "app.js"
INDEX_HTML = Path(sys.argv[2]) if len(sys.argv) > 2 else WEB / "static" / "index.html"
MUTANT = int(os.environ.get("DBG_FRONT_MUTANT") or 0)
# 版本号只要不是"这次改 app.js 之前的旧值"即可(不钉死具体名字)
STALE_JS = {"20261209-alerts", "20261210-twolevel", "20261210-twolevel2",
            "20261210-linear", "20261210-straight", "20261211-avoidgate",
            "20261212-aimbbox", "20261215-calpar"}

# 迷你 DOM / find_node / _block 取自 test_two_level_front.py(不另维护一份)
import importlib.util                                                        # noqa: E402

_spec = importlib.util.spec_from_file_location(
    "_twf", Path(__file__).with_name("test_two_level_front.py"))
_twf = importlib.util.module_from_spec(_spec)
_sys_argv = sys.argv
sys.argv = ["x"]
_spec.loader.exec_module(_twf)
sys.argv = _sys_argv
DOM = _twf.HARNESS.split("// ============================ 场景")[0]
ROW_BLOCK = ("// ---- 双仓示教(右臂 B3/B4/B5)", "document.getElementById('flActsLeft')")
BAR_BLOCK = ("// ===== 点位调试(2026-12-22): 逐点停到",
             "document.getElementById('flRefresh').addEventListener")
API_NAMES = ("flDbgStart", "flDbgGoto", "flDbgStop", "flDbgExit", "flDbgAdopt",
             "flDbgStatus", "cartJog", "cartRotate")

PRE = r"""
// ============================ 点位调试专用桩 ============================
let flCfg = null;                       // app.js 里是模块级变量(取段之外),这里补上
// 桩的 fetch 返回 CFG = "服务端这一拍的应答"; STATUS = 服务端的会话状态。真服务端每次
// 序列化一份新的给页面, 页面手里的那份(flCfg.debug)不会跟着服务端变 —— 这里用 server()
// 拷一份来模拟, 两者共用一个对象的话会话一没页面就"立刻知道", 轮询节奏就不是真的了
let STATUS = null;
const timers = [];
const setInterval = (fn, ms) => { timers.push([fn, ms]); return timers.length; };
document.querySelectorAll = sel => ['flActsRight', 'flActsLeft'].flatMap(id => REG[id] ? REG[id].querySelectorAll(sel) : []);
/*__BARS__*/
"""

SCENES = r"""
// ============================ 场景 ============================
let failed = 0;
// 按钮处理里"发完就不管"的轮询(flDbgTick)要走好几个微任务才跑完; await 0 只让一个微任务 ——
// 场景之间必须等到宏任务边界, 否则上一场没跑完的轮询会拿着旧状态串进下一场
const settle = () => new Promise(r => setTimeout(r, 0));
async function run(name, verify) {
  await settle();
  reset();
  try { await verify(); await settle(); console.log('[PASS] ' + name); }
  catch (e) { await settle(); failed++; console.log('[FAIL] ' + name + '  → ' + String(e.message).split('\n').slice(0, 4).join(' | ').slice(0, 700)); }
}
const wp = (x) => ({ joints_deg: [x, 0, 0, 0, 0, 0, 0], created: 't',
                     end_pose: { position: [x / 1000, 0, 0], orientation: [0, 0, 0, 1] } });
const act = (wps, extra) => ({ title: 't', waypoints: wps, speed: null, vacuum: null,
                               ...(extra || {}) });
function cfg() {           // 流水线3 形态: 双仓开、右臂 B4 右仓分层
  return { cutter: { enabled: true }, gate: { mode: 'startup' }, safety: {},
    arms: { armleft: { actions: { A1_transfer: act([wp(1)]), A2_place: act([wp(2), wp(3)]) },
                       align: {}, post_grippers: {} },
            armright: { actions: { B0_pre: act([]), B1_approach: act([]),
                                   B2_pick: act([wp(-43800), wp(-43600)]),
                                   B3_transfer: act([wp(10), wp(11), wp(12)], { bins: { split: 2, tail: [wp(13)] } }),
                                   B4_place: act([wp(20)], { bins: { split: 0, tail: [wp(21)], low: { L: [], R: [wp(22)] } } }),
                                   B5_extra: act([wp(60)], { bins: { split: 0, tail: [wp(61), wp(62)] } }) },
                     bins: { enabled: true, rounds_per: 2, only: 'auto', two_level: { L: false, R: true } },
                     align: {}, align2: {}, post_grippers: {} } } };
}
const ready = (over) => Object.assign({
  arm: 'armright', state: 'ready', busy: false, error: null, pbvs: true, hint: null,
  calibrated_at: '2026-12-22 10:21:33', adopted: false, can_adopt: false,
  delta_mm: [29.0, 0.0, -38.6], rot_deg: 8.28, rot_axis: [0, -1, 0], n_lists: 8,
  run: { 'B2_pick|L|0|0': [-409, -180, -0], 'B2_pick|L|0|1': [-407, -57, 6],
         'B3_transfer|R|0|0': [-333, 60, 124], 'B4_place|R|1|0': [-380, -190, 235] },
  at: { action: 'B2_pick', bin: 'L', low: false, index: 1, id: 'B2_pick|L|0|1' },
  target: { action: 'B2_pick', bin: 'L', low: false, index: 1, id: 'B2_pick|L|0|1' },
  pose: { pos_mm: [-405.8, -57.5, 6.3], joints: [] },
  offset_mm: [1.2, -0.5, 0.3], offset_deg: 0.4,
  lines: ['[10:21:33] 定标完成', '[10:22:01] 已停在 B2_pick 点2'] }, over || {});
const noDbg = { expected: { armright: true, armleft: false }, sessions: {}, last_exit: {} };
const server = () => (CFG = JSON.parse(JSON.stringify(STATUS)));   // 服务端状态变了之后调一次
// 载入一份"配置载荷"(含/不含 debug 块)并画两臂动作列表 + 调试栏
function load(r) {
  flCfg = r;
  STATUS = JSON.parse(JSON.stringify((r && r.debug) || { sessions: {}, last_exit: {} }));
  server();
  flDbgLast = {}; flDbgSeen = {}; flDbgTickN = 0;
  for (const k of 'LR') REG['flDbgRead' + k].textContent = '';   // 新页面: 读数是空的
  rr();
}
const rr = () => {
  REG.flActsRight = mkEl('div'); REG.flActsLeft = mkEl('div');
  flRenderActions('armright', 'flActsRight', flCfg);
  flRenderActions('armleft', 'flActsLeft', flCfg);
  flDbgRender();
};
const txt = el => el.textContent.replace(/\s+/g, ' ');
const bar = k => REG['flDbg' + k];
const btn = (k, op, pbvs) => bar(k).querySelectorAll('[data-op="' + op + '"]').filter(b => pbvs === undefined || b.dataset.pbvs === pbvs);
const click = b => flDbgHandle({ type: 'click', target: b });
const rowClick = b => flHandleAction({ type: 'click', target: b });
const gos = (arm) => REG[arm === 'armright' ? 'flActsRight' : 'flActsLeft'].querySelectorAll('[data-op="dbggo"]');
const go = (arm, act, i, bin, low) => gos(arm).filter(b => b.dataset.act === act && b.dataset.index === String(i)
  && b.dataset.bin === (bin || 'L') && b.dataset.low === (low ? '1' : '0'))[0];
const st = k => REG['flDbgState' + k].textContent;
const rd = k => REG['flDbgRead' + k].textContent;
const last = () => posts[posts.length - 1];
const has = (s, x) => { assert(s.includes(x), '缺「' + x + '」: ' + s.slice(0, 160)); };
const none = (s, x) => { assert(!s.includes(x), '不该有「' + x + '」'); };
const withR = (over, extra) => ({ config: cfg(), debug: Object.assign(
  { expected: noDbg.expected, last_exit: {}, sessions: { armright: ready(over) } }, extra || {}) });

(async () => {
  // ---- F1 旧后端: 配置载荷里没有 debug 块 ----
  await run('F1 旧后端: 调试栏不出、路点行不加东西、不轮询', async () => {
    load({ config: cfg(), debug: noDbg });              // 先是新后端: 栏是显示着的
    for (const k of 'LR') assert.strictEqual(bar(k).style.display, '');
    load({ config: cfg() });                            // 换成旧后端(载荷里没有 debug 块)
    for (const k of 'LR') { assert.strictEqual(bar(k).style.display, 'none'); }
    assert.strictEqual(gos('armright').length, 0);
    assert.strictEqual(gos('armleft').length, 0);
    assert(!txt(REG.flActsRight).includes('实跑'));
    for (let i = 0; i < 7; i++) await flDbgTick();
    assert.strictEqual(gets.length, 0);
    assert.strictEqual(timers.length, 1);
  });

  // ---- F2 新后端·未进调试 ----
  await run('F2 未进调试: 出两个开始按钮(带 PBVS 只给启动时会做 PBVS 的臂), 说明试跑不含 Δ', async () => {
    load({ config: cfg(), debug: noDbg });
    for (const k of 'LR') assert.strictEqual(bar(k).style.display, '');
    assert.strictEqual(btn('R', 'dbgstart', '1')[0].hidden, false);
    assert.strictEqual(btn('R', 'dbgstart', '0')[0].hidden, false);
    assert.strictEqual(btn('L', 'dbgstart', '1')[0].hidden, true);      // 左臂启动不做 PBVS
    assert.strictEqual(btn('L', 'dbgstart', '0')[0].hidden, false);
    for (const op of ['dbgrecal', 'dbgadopt', 'dbgstop', 'dbgexit'])
      for (const k of 'LR') assert.strictEqual(btn(k, op)[0].hidden, true, op + k);
    has(st('R'), '不含 PBVS Δ'); has(st('R'), '开始调试·带 PBVS');
    has(st('L'), '不做 PBVS'); has(st('L'), '不开 PBVS');
    assert.strictEqual(REG.flDbgPadR.hidden, true);
    assert.strictEqual(REG.flDbgLogR.hidden, true);
    assert.strictEqual(gos('armright').length, 0);
  });
  await run('F2a 点「开始调试·带 PBVS」: 先确认(写明臂会动), 再提交 {arm, pbvs:true} 并刷新', async () => {
    load({ config: cfg(), debug: noDbg });
    click(btn('R', 'dbgstart', '1')[0]);
    await 0;
    has(confirms[0], '回观察位'); has(confirms[0], '臂会动');
    assert.deepStrictEqual(posts, [['/api/flow/debug/start', { arm: 'armright', pbvs: true }]]);
    assert.strictEqual(refreshed, 1);
  });
  await run('F2b 点「开始调试·不开 PBVS」: 提交 {arm, pbvs:false}', async () => {
    load({ config: cfg(), debug: noDbg });
    click(btn('L', 'dbgstart', '0')[0]);
    await 0;
    has(confirms[0], '臂不动');
    assert.deepStrictEqual(posts, [['/api/flow/debug/start', { arm: 'armleft', pbvs: false }]]);
  });
  await run('F2c 没进调试但本臂会做 PBVS: 覆盖确认框提醒别把 Δ 烤进点位; 另一臂不提醒', async () => {
    load({ config: cfg(), debug: noDbg });
    rowClick(REG.flActsRight.querySelectorAll('[data-op="wpow"]')[0]);
    has(confirms[0], '用当前臂位姿覆盖'); has(confirms[0], '会把 Δ 烤进点位');
    rowClick(REG.flActsLeft.querySelectorAll('[data-op="wpow"]')[0]);
    none(confirms[1], '烤进点位');
  });
  await run('F2d 取消确认框: 不提交', async () => {
    load({ config: cfg(), debug: noDbg });
    confirmAns = false;
    click(btn('R', 'dbgstart', '1')[0]);
    await 0;
    assert.strictEqual(posts.length, 0);
  });

  // ---- F3 定标中 ----
  await run('F3 定标中: 开始按钮收起; 重新定标(灰)/停/退出 在; 点动区与「到这」不出', async () => {
    const s = { arm: 'armright', state: 'calibrating', busy: true, pbvs: true };
    load({ config: cfg(), debug: { expected: noDbg.expected, last_exit: {},
                                    sessions: { armright: s } } });
    assert.strictEqual(btn('R', 'dbgstart', '1')[0].hidden, true);
    assert.strictEqual(btn('R', 'dbgstart', '0')[0].hidden, true);
    assert.strictEqual(btn('R', 'dbgrecal')[0].hidden, false);
    assert.strictEqual(btn('R', 'dbgrecal')[0].disabled, true);
    assert.strictEqual(btn('R', 'dbgstop')[0].hidden, false);
    assert.strictEqual(btn('R', 'dbgstop')[0].disabled, false);
    assert.strictEqual(btn('R', 'dbgexit')[0].hidden, false);
    has(st('R'), '定标中');
    assert.strictEqual(REG.flDbgPadR.hidden, true);
    assert.strictEqual(REG.flDbgLogR.hidden, false);
    assert.strictEqual(gos('armright').length, 0);
  });
  await run('F3a 点「停」: 提交 stop, 不重画动作列表', async () => {
    load({ config: cfg(), debug: { expected: noDbg.expected, last_exit: {},
                                    sessions: { armright: { arm: 'armright', state: 'calibrating', busy: true } } } });
    click(btn('R', 'dbgstop')[0]);
    await 0;
    assert.deepStrictEqual(posts, [['/api/flow/debug/stop', { arm: 'armright' }]]);
    assert.strictEqual(refreshed, 0);
    click(btn('R', 'dbgexit')[0]);
    await 0;
    assert.deepStrictEqual(last(), ['/api/flow/debug/exit', { arm: 'armright' }]);
  });

  // ---- F4 就绪带 Δ ----
  await run('F4a 就绪带 Δ: 状态写 Δ 与转角; 点动区/日志 出; 覆盖确认框说明已扣 Δ', async () => {
    load(withR());
    has(st('R'), 'Δ = [29, 0, -38.6] mm'); has(st('R'), '转 8.28°'); has(st('R'), '定标于 10:21:33');
    assert.strictEqual(REG.flDbgPadR.hidden, false);
    assert.strictEqual(REG.flDbgLogR.hidden, false);
    assert.strictEqual(REG.flDbgPadL.hidden, true);
    rowClick(REG.flActsRight.querySelectorAll('[data-op="wpow"]')[1]);
    has(confirms[0], '自动扣掉启动 Δ'); none(confirms[0], '烤进点位');
  });
  await run('F4b 路点行「到这」+「实跑」: 共享段/左右仓尾段/低位/普通动作 的 data-* 与后端字段一致', async () => {
    load(withR());
    const got = gos('armright').map(b => [b.dataset.act, +b.dataset.index, b.dataset.bin, b.dataset.low, b.dataset.arm]);
    assert.deepStrictEqual(got, [
      ['B2_pick', 0, 'L', '0', 'armright'], ['B2_pick', 1, 'L', '0', 'armright'],
      ['B3_transfer', 0, 'L', '0', 'armright'], ['B3_transfer', 1, 'L', '0', 'armright'],   // 共享段两点
      ['B3_transfer', 2, 'L', '0', 'armright'],                                            // 左仓尾段(点3)
      ['B3_transfer', 0, 'R', '0', 'armright'],                                            // 右仓尾段
      ['B4_place', 0, 'R', '1', 'armright'],                                               // 右仓第 1 次低位
      ['B4_place', 0, 'L', '0', 'armright'],                                               // 高位左仓
      ['B4_place', 0, 'R', '0', 'armright'],                                               // 高位右仓
      ['B5_extra', 0, 'L', '0', 'armright'], ['B5_extra', 0, 'R', '0', 'armright'], ['B5_extra', 1, 'R', '0', 'armright']],
      JSON.stringify(got));
    assert.strictEqual(gos('armleft').length, 0);                        // 左臂没进调试
    has(txt(go('armright', 'B2_pick', 1).closest('div')), '→ 实跑 [-407, -57, 6]mm');
    has(txt(go('armright', 'B3_transfer', 0, 'R').closest('div')), '→ 实跑 [-333, 60, 124]mm');
    has(txt(go('armright', 'B4_place', 0, 'R', true).closest('div')), '→ 实跑 [-380, -190, 235]mm');
    none(txt(go('armright', 'B5_extra', 0).closest('div')), '实跑');   // 会话没给坐标: 只出按钮
    // 路点行上的 data-wp(轮询高亮用)
    assert.deepStrictEqual(REG.flActsRight.querySelectorAll('[data-wp]').map(e => e.dataset.wp).slice(0, 3),
                           ['B2_pick|L|0|0', 'B2_pick|L|0|1', 'B3_transfer|L|0|0']);
  });
  await run('F4c 点「到这」: 请求体 = {arm, action, index, bin, low}(尾段/低位照样带对)', async () => {
    load(withR());
    rowClick(go('armright', 'B2_pick', 1));
    await 0;
    assert.deepStrictEqual(posts.pop(), ['/api/flow/debug/goto', { arm: 'armright', action: 'B2_pick', index: 1, bin: 'L', low: false }]);
    rowClick(go('armright', 'B3_transfer', 0, 'R'));
    await 0;
    assert.deepStrictEqual(posts.pop(), ['/api/flow/debug/goto', { arm: 'armright', action: 'B3_transfer', index: 0, bin: 'R', low: false }]);
    rowClick(go('armright', 'B4_place', 0, 'R', true));
    await 0;
    assert.deepStrictEqual(posts.pop(), ['/api/flow/debug/goto', { arm: 'armright', action: 'B4_place', index: 0, bin: 'R', low: true }]);
  });
  await run('F4d 读数: 当前位 / 停在哪点 / 离目标点实跑位的偏差; 臂所在的行高亮', async () => {
    load(withR());
    assert.strictEqual(rd('R'), '');                     // 还没轮询
    await flDbgTick();
    has(rd('R'), '当前 [-405.8, -57.5, 6.3] mm');
    has(rd('R'), '停在 B2 点2');
    has(rd('R'), '离 B2 点2 实跑位 (1.2, -0.5, 0.3) mm, 共 1.3 mm');   // √(1.44+0.25+0.09)=1.33
    has(rd('R'), '姿态差 0.4°');
    assert.strictEqual(REG.flDbgLogR.textContent, '[10:21:33] 定标完成\n[10:22:01] 已停在 B2_pick 点2');
    const lit = REG.flActsRight.querySelectorAll('[data-wp]').filter(e => e.style.background === '#15321f').map(e => e.dataset.wp);
    assert.deepStrictEqual(lit, ['B2_pick|L|0|1']);
  });
  await run('F4e 右仓尾段的点在文案里按有效序号叫「点3」', async () => {
    const t = { action: 'B3_transfer', bin: 'R', low: false, index: 0, id: 'B3_transfer|R|0|0' };
    load(withR({ at: t, target: t }));
    await flDbgTick();
    has(rd('R'), '停在 B3 右仓点3'); has(rd('R'), '离 B3 右仓点3 实跑位');
  });
  await run('F4f 调试栏点动: 平移走 cartJog(步距 mm→m, 坐标系), 旋转走 cartRotate; 不重画', async () => {
    load(withR());
    REG.flDbgStepR.value = '2'; REG.flDbgFrameR.value = 'tool'; REG.flDbgRotR.value = '5';
    const j = key => btn('R', 'dbgjog').filter(b => b.dataset.key === key)[0];
    click(j('x+')); await 0;
    assert.deepStrictEqual(posts.pop(), ['/api/cartesian/jog', { arm: 'armright', axis: 'x', distance: 0.002, frame: 'tool', step_m: 0.002 }]);
    REG.flDbgFrameR.value = 'base'; REG.flDbgStepR.value = '10';
    click(j('z-')); await 0;
    assert.deepStrictEqual(posts.pop(), ['/api/cartesian/jog', { arm: 'armright', axis: 'z', distance: -0.01, frame: 'base', step_m: 0.01 }]);
    click(j('rz-')); await 0;
    assert.deepStrictEqual(posts.pop(), ['/api/cartesian/rotate', { arm: 'armright', axis: 'rz', angle_deg: -5, frame: 'base' }]);
    click(j('ry+')); await 0;
    assert.deepStrictEqual(posts.pop(), ['/api/cartesian/rotate', { arm: 'armright', axis: 'ry', angle_deg: 5, frame: 'base' }]);
    assert.strictEqual(refreshed, 0);
    assert.strictEqual(btn('R', 'dbgjog').length, 12);
  });
  await run('F4g 重新定标 / 沿用右臂Δ: 按钮出现条件与请求体', async () => {
    load(withR());
    assert.strictEqual(btn('R', 'dbgrecal')[0].hidden, false);
    assert.strictEqual(btn('R', 'dbgadopt')[0].hidden, true);
    click(btn('R', 'dbgrecal')[0]); await 0;
    has(confirms[0], '回观察位');
    assert.deepStrictEqual(posts.pop(), ['/api/flow/debug/start', { arm: 'armright', pbvs: true }]);
    const l = ready({ arm: 'armleft', delta_mm: [12.3, 45.6, -7.8], can_adopt: true });
    load({ config: cfg(), debug: { expected: { armleft: true, armright: true }, last_exit: {},
                                    sessions: { armright: ready(), armleft: l } } });
    assert.strictEqual(btn('L', 'dbgadopt')[0].hidden, false);
    has(st('L'), '沿用右臂Δ');
    click(btn('L', 'dbgadopt')[0]); await 0;
    assert.deepStrictEqual(posts.pop(), ['/api/flow/debug/adopt', { arm: 'armleft' }]);
    const ad = ready({ arm: 'armleft', adopted: true });
    load({ config: cfg(), debug: { expected: noDbg.expected, last_exit: {}, sessions: { armleft: ad } } });
    has(st('L'), '沿用自右臂');
    assert.strictEqual(btn('L', 'dbgadopt')[0].hidden, true);            // 已沿用: 不再出
  });

  // ---- F5 轮询 ----
  await run('F5a 轮询: 会话形态变了才重画; 状态载荷接管路点行的「到这」', async () => {
    const cal = { arm: 'armright', state: 'calibrating', busy: true };
    load({ config: cfg(), debug: { expected: noDbg.expected, last_exit: {}, sessions: { armright: cal } } });
    STATUS.sessions.armright = ready();                  // 服务端: 定标完成(页面还停在定标中)
    server();
    await flDbgTick();
    assert.strictEqual(refreshed, 1);                    // 变了 → 重画(真页面里 flRefresh 会重画路点行)
    assert.strictEqual(flCfg.debug, CFG);                // 页面手里的会话状态换成了这一拍的应答
    rr();
    assert.strictEqual(gos('armright').length, 12);      // 就绪后路点行出了「到这」
    await flDbgTick();
    assert.strictEqual(refreshed, 1);                    // 没变 → 不重画
  });
  await run('F5b 轮询: 会话自动失效 → 原因只提示一次; 动作列表跟着重画', async () => {
    load(withR());
    await flDbgTick();                                   // 页面先见过这个会话
    gets.length = 0; refreshed = 0;
    STATUS.sessions = {}; STATUS.last_exit = { armright: { at: '2026-12-22 10:30:00', reason: '底盘位置变了' } };
    server();
    await flDbgTick();                                   // 页面还以为有会话: 1 秒内就跟上
    assert.strictEqual(toasts.filter(t => t[1] === 'error').length, 1);
    has(toasts[0][0], '右臂点位调试已自动结束: 底盘位置变了');
    assert.strictEqual(refreshed, 1);
    await flDbgTick();
    assert.strictEqual(toasts.length, 1);                // 同一条不再提示
    rr();
    assert.strictEqual(gos('armright').length, 0);
    has(st('R'), '不含 PBVS Δ');
  });
  await run('F5c 轮询节奏: 有会话每拍都拉, 没会话 5 拍拉一次; 在途时不重入', async () => {
    load({ config: cfg(), debug: noDbg });
    for (let i = 0; i < 4; i++) await flDbgTick();
    assert.strictEqual(gets.length, 0);
    await flDbgTick();
    assert.strictEqual(gets.length, 1);
    STATUS.sessions.armright = ready();                  // 别的页面开了调试: 本页还不知道
    server();
    for (let i = 0; i < 5 && gets.length < 2; i++) await flDbgTick();
    assert.strictEqual(gets.length, 2);                  // 上一次空闲轮询之后第 5 拍拿到
    for (let i = 0; i < 3; i++) await flDbgTick();       // 拿到会话后: 每拍都拉
    assert.strictEqual(gets.length, 5);
    flDbgPolling = true; await flDbgTick(); assert.strictEqual(gets.length, 5); flDbgPolling = false;
  });

  // ---- F6/F7/F8 不带 Δ / 读不到臂 / 失败 ----
  await run('F6 不带 Δ 的就绪会话(不开 PBVS): 文案带原因; 「到这」照出; 覆盖说明按原位姿记', async () => {
    const s = ready({ delta_mm: null, rot_deg: null, pbvs: false, hint: '不开 PBVS:到点/覆盖都是原示教点' });
    load(withR(s));
    has(st('R'), '不带 Δ'); has(st('R'), '不开 PBVS:到点/覆盖都是原示教点');
    assert.strictEqual(btn('R', 'dbgrecal')[0].hidden, true);          // 不开 PBVS 的会话没有「重新定标」
    assert.strictEqual(gos('armright').length, 12);
    rowClick(REG.flActsRight.querySelectorAll('[data-op="wpow"]')[0]);
    has(confirms[0], '本次不带 Δ');
  });
  await run('F7 读不到臂的位置: 读数给提示, 不出数', async () => {
    load(withR({ pose: null, at: null, offset_mm: null }));
    assert.strictEqual(rd('R'), '');
    await flDbgTick();
    has(rd('R'), '读不到臂的位置');
  });
  await run('F7b 会话结束后读数清空, 不留旧数; 所在行高亮撤掉', async () => {
    load(withR());
    await flDbgTick();
    has(rd('R'), '当前');
    STATUS.sessions = {};
    server();
    await flDbgTick();
    assert.strictEqual(rd('R'), '');
    assert.strictEqual(REG.flActsRight.querySelectorAll('[data-wp]').filter(e => e.style.background === '#15321f').length, 0);
  });
  await run('F8 调试失败: 写原因, 点动区收起, 可退出', async () => {
    load({ config: cfg(), debug: { expected: noDbg.expected, last_exit: {},
                                    sessions: { armright: { arm: 'armright', state: 'failed', busy: false, pbvs: true, error: '画面未找到指定码' } } } });
    has(st('R'), '调试失败: 画面未找到指定码');
    assert.strictEqual(REG.flDbgPadR.hidden, true);
    assert.strictEqual(btn('R', 'dbgexit')[0].hidden, false);
    assert.strictEqual(gos('armright').length, 0);
  });

  console.log(failed ? `\n==== ${failed} 项未通过 ====` : '\n==== ALL PASS ====');
  process.exit(failed ? 1 : 0);
})();
"""

MUTANTS = {
    1: ("到点请求体丢掉 low", "index, bin: bin || 'L', low: !!low })",
        "index, bin: bin || 'L' })", "[FAIL] F4c"),
    2: ("未就绪也出「到这」", "if (!ss || ss.state !== 'ready') return '';",
        "if (!ss) return '';", "[FAIL] F3 "),
    3: ("旧后端不隐藏调试栏", "if (!d) { bar.style.display = 'none'; continue; }",
        "if (!d) { continue; }", "[FAIL] F1 "),
    4: ("所在行高亮常开", "(atId && el.dataset.wp === atId) ? '#15321f' : ''",
        "'#15321f'", "[FAIL] F4d"),
}


def run_node(node, script):
    r = subprocess.run([node, "-e", script], capture_output=True, text=True, timeout=120)
    return r.returncode, (r.stdout + r.stderr).rstrip()


def main() -> int:
    node = _twf.find_node()
    if not node:
        print("!! 找不到 node(VS Code / Cursor 远程 server 自带的那个)")
        return 2
    js = APP_JS.read_text(encoding="utf-8")
    html = INDEX_HTML.read_text(encoding="utf-8")
    FAILS = []

    def chk(name, ok, info=""):
        FAILS.append(bool(ok))
        print(f"[{'PASS' if ok else 'FAIL'}] {name}  {info}")
        return bool(ok)

    ver = re.findall(r'src="/static/app\.js\?v=([^"]+)"', html)
    chk("H1 index.html 的 app.js 版本号已升(不是已知旧值)",
        len(ver) == 1 and ver[0] not in STALE_JS, str(ver))
    bars = {}
    for k in "LR":
        m = re.search(r'<div id="flDbg%s" style="display:none;.*?(?=\n\s*<div id="flActs%s"></div>)'
                      % (k, "Left" if k == "L" else "Right"), html, re.S)
        bars[k] = m.group(0) if m else ""
    ops = ("dbgstart", "dbgrecal", "dbgadopt", "dbgstop", "dbgexit", "dbgjog")
    chk("H2 index.html 两臂各有一条调试栏(默认隐藏): 全部按钮 + 读数/日志/点动区的 id",
        all(bars[k] and bars[k].count('data-op="dbgstart"') == 2
            and bars[k].count('data-op="dbgjog"') == 12
            and all(f'data-op="{o}"' in bars[k] for o in ops)
            and all(f'id="flDbg{n}{k}"' in bars[k]
                    for n in ("State", "Pad", "Log", "Read", "Step", "Frame", "Rot"))
            for k in "LR"), f"L {len(bars['L'])} 字节 / R {len(bars['R'])} 字节")
    chk("H3 调试栏的按钮都带 data-arm, 两臂各归各",
        all(f'data-arm="{a}"' in bars[k] and bars[k].count('data-arm=') == 18
            for k, a in (("L", "armleft"), ("R", "armright"))))
    chk("H4 index.html 使用步骤里有「调点位(点位调试)」一条, 写明带/不开 PBVS 两个入口",
        "调点位(点位调试)" in html
        and "开始调试·不开 PBVS" in html.split("调点位(点位调试)")[1][:900])
    chk("H5 调试栏标记里没有 emoji 变体符(VS16), 不会带进不稳定的字符",
        all(bars[k] and "\ufe0f" not in bars[k] for k in "LR"))
    try:
        rows = _twf._block(js, *ROW_BLOCK)
        barjs = _twf._block(js, *BAR_BLOCK)
    except SystemExit as e:
        rows = barjs = ""
        chk("H6 app.js 代码段取得出来", False, str(e))
    if rows and barjs:
        # 左臂动作列表(裁剪方案)用到取段之前的两段常量(视觉吸取的步骤说明),一并带上
        pre = "\n".join(m.group(0) for m in re.finditer(
            r"^const FL_PICK_STEPS(?:_CUT)? = \[.*?^\];", js, re.M | re.S))
        chk("H6a 取段之前的两段常量(FL_PICK_STEPS / FL_PICK_STEPS_CUT)取得出来",
            pre.count("const FL_PICK_STEPS") == 2)
        rows = pre + "\n" + rows
        chk("H6 app.js 代码段取得出来: 路点行那段带 flDbgBits(回归按锚点切的段里), 调试栏那段带轮询",
            all(x in rows for x in ("function flDbgBits(", "function flDbgNote(",
                                    "op === 'dbggo'"))
            and all(x in barjs for x in ("function flDbgRender(", "function flDbgLive(",
                                         "function flDbgHandle(", "async function flDbgTick(")))
    api_lines = [line for line in js.splitlines()
                 if re.match(r"\s+(%s):\s+.*,$" % "|".join(API_NAMES), line)]
    chk("H7 app.js 的 API 定义行取得出来(请求体用的是线上那几行)",
        len(api_lines) == len(API_NAMES), str(len(api_lines)))
    chk("H8 flRender 末尾填调试栏; 轮询在页面加载时启动",
        re.search(r"^  flDbgRender\(\);\n  flRenderActions\('armleft'", js, re.M) is not None
        and "flDbgTick(); setInterval(flDbgTick, 1000);" in js)
    if rows and barjs and len(api_lines) == len(API_NAMES):
        # 页面加载时启动轮询那一行写在取段之外: 原样取出来接在调试栏那段后面
        m_tick = re.search(r"^flDbgTick\(\); setInterval\(flDbgTick, 1000\);.*$", js, re.M)
        assert m_tick, "app.js 里找不到启动轮询那一行"
        barjs = barjs + "\n" + m_tick.group(0)
        if MUTANT:
            # 改坏对照: 在各自那段文本里把一处改坏, 对应用例必须红
            name, old, new, want = MUTANTS[MUTANT]
            parts = (rows, barjs, "\n".join(api_lines))
            assert sum(x.count(old) for x in parts) == 1, \
                f"变异 {MUTANT} 的锚点命中 {sum(x.count(old) for x in parts)} 次"
            rows2, barjs2, api2 = (x.replace(old, new) for x in parts)
        else:
            rows2, barjs2, api2 = rows, barjs, "\n".join(api_lines)

        script = (DOM.replace("/*__API__*/", "const API = {\n" + api2 + "\n};")
                  .replace("/*__BLOCK__*/", PRE.replace("/*__BARS__*/",
                      "parseInto((() => { const h = mkEl('div'); REG.flDbgL = h; return h; })(), %s);\n"
                      "REG.flDbgL = REG.flDbgL.children[0];\n"
                      "parseInto((() => { const h = mkEl('div'); REG.flDbgR = h; return h; })(), %s);\n"
                      "REG.flDbgR = REG.flDbgR.children[0];\n"
                      "for (const k of 'LR') { const fix = el => { if (typeof el.style === 'string') {"
                      " const was = el.style; el.style = {}; if (/display:\\s*none/.test(was)) el.style.display = 'none'; } };"
                      " const walk = el => { fix(el); if (el.id) REG[el.id] = el; el.children.forEach(walk); };"
                      " walk(REG['flDbg' + k]); }" % (
                          json.dumps(bars["L"], ensure_ascii=False),
                          json.dumps(bars["R"], ensure_ascii=False)))
                        + rows2 + "\n" + barjs2) + SCENES)
        rc, out = run_node(node, script)
        for line in out.splitlines():
            if line.startswith(("[PASS]", "[FAIL]", "====", "!!")) or "Error" in line:
                print("  " + line[:260])
        fails = [line for line in out.splitlines() if line.startswith("[FAIL] ")]
        if MUTANT:
            chk(f"M 变异 {MUTANT}({MUTANTS[MUTANT][0]})被对应用例抓到",
                rc != 0 and any(line.startswith(want) for line in fails),
                f"rc={rc} 红了 {len(fails)} 项")
        else:
            chk("N node 真跑全部通过", rc == 0 and "ALL PASS" in out and not fails,
                f"rc={rc} 未通过 {len(fails)}")
            if "ALL PASS" not in out and not fails:      # 整段崩了(没有逐项结论): 留现场
                print(out[-1800:])
    n_fail = sum(1 for ok in FAILS if not ok)
    print(f"\n==== {len(FAILS) - n_fail}/{len(FAILS)} 通过(node: {node}; app.js={APP_JS}) ====")
    return 1 if n_fail else 0


if __name__ == "__main__":
    sys.exit(main())
