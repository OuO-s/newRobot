#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""前端逻辑回归(node 里真跑 app.js 的代码段,只编译不执行抓不到回调里的运行时错误):
  1) 物料检测页「整箱标号表」pkRenderRows;
  2) 告警横幅(告警中心)整段 —— 2026-12-09 改造后:
     两级显示(预警黄/警报红)、多条并存只显最严重的一条并摘要其余、
     暂停中的环节给那一步专属的「继续」(文案/确认框/放行参数)、「停止」、
     不能只消警、响铃与静音、服务还没重启到新版时回退旧接口。
自带对照: 把关键行为改坏的版本必须被对应用例抓到。
运行: python3 tests/test_pick_front.py"""
import glob
import os
import shutil
import subprocess
import sys
from pathlib import Path

WEB = Path(__file__).resolve().parents[1]
APP_JS = WEB / "static" / "app.js"
INDEX_HTML = WEB / "static" / "index.html"


def find_node():
    c = [shutil.which("node")]
    for pat in ("~/.vscode-server/cli/servers/Stable-*/server/node",
                "~/.vscode-server/cli/servers/*/server/node",
                "~/.cursor-server/bin/*/*/node", "~/.cursor-server/bin/*/node",
                "~/.vscode-server/bin/*/node"):
        c += sorted(glob.glob(os.path.expanduser(pat)), key=os.path.getmtime,
                    reverse=True)
    for p in c:
        if p and os.path.isfile(p) and os.access(p, os.X_OK):
            return p
    return None


HARNESS = r"""
// 由 tests/test_pick_front.py 拼接执行: 桩环境 + app.js 原样代码段 + 场景
const assert = require('assert');
function mkEl(tag) {
  const el = {
    tag, textContent: '', value: '', className: '', title: '', _html: '',
    style: {}, children: [], l: {},
    addEventListener(ev, fn) { this.l[ev] = fn; },
    appendChild(c) { this.children.push(c); },
    querySelector(sel) {
      if (!this._q) this._q = {};
      if (!this._q[sel]) this._q[sel] = mkEl(sel);
      return this._q[sel];
    },
  };
  // 真实 DOM: tbody.innerHTML = '' 会清掉子行(桩也要清,否则上一场景的行会残留)
  Object.defineProperty(el, 'innerHTML', {
    get() { return this._html; },
    set(v) { this._html = v; if (v === '') this.children = []; },
  });
  return el;
}
const els = {};
for (const id of ['ivBanner', 'ivMsg', 'ivSub', 'ivAck', 'ivResume', 'ivStop', 'ivIco',
                  'ivSound', 'ivWebhook', 'ivHookSave', 'ivHookTest', 'pkBagTable'])
  els[id] = mkEl(id);
const tbody = mkEl('tbody');
// setInterval 全部截获(横幅轮询/响铃),由用例手动触发
const intervals = [];
const document = {
  activeElement: null,
  getElementById: (id) => els[id],
  querySelector: (sel) => sel === '#pkBagTable tbody' ? tbody : null,
  createElement: (tag) => mkEl(tag),
};
const toasts = [], starts = [], acks = [], hooks = [], resumes = [], stops = [];
let ivState = { active: false, signal: null, flow_hold: null, webhook_url: 'http://127.0.0.1:9/h' };
let newApi = true;            // false = 服务还没重启到新版: /api/alerts 一律 404
let snap = null;              // 新接口 /api/alerts 的快照; null = alGet 报 404 之外不走它
let resumeAnswer = { ok: true, resumed: true };
let testCalls = 0, confirmMsg = '', confirmAns = true, ackThrow = null, resumeThrow = null;
const toast = (m, t) => toasts.push([m, t]);
const confirm = (m) => { confirmMsg = m; return confirmAns; };
const pkStart = (n, d) => starts.push([n, d]);
const setInterval = (fn, ms) => { intervals.push([fn, ms]); return intervals.length; };
const err404 = () => Object.assign(new Error('Not Found'), { status: 404 });
function mkSnap(active, paused) {
  return { ok: true, active, paused: paused || [], history: [], webhook_url: 'http://127.0.0.1:9/h' };
}
const API = {
  alGet: async () => { if (!newApi) throw err404(); return snap; },
  alAck: async (b) => {
    if (!newApi) throw err404();
    if (ackThrow) throw ackThrow;
    acks.push(b);
    snap = mkSnap(b.signal_id != null ? snap.active.filter(s => s.id !== b.signal_id)
                                      : snap.active.slice(1), snap.paused);
    return { ok: true, cleared: b.signal_id != null ? [b.signal_id] : [1] };
  },
  alResume: async (b) => {
    if (!newApi) throw err404();
    if (resumeThrow) throw resumeThrow;
    resumes.push(b);
    return resumeAnswer;
  },
  ivGet: async () => ivState,
  ivAck: async (b) => {
    if (ackThrow) throw ackThrow;
    acks.push(b);
    ivState = { ...ivState, active: false, signal: null };
    return { cleared: true };
  },
  ivTest: async () => {
    testCalls++;
    ivState = { ...ivState, active: true, signal: { id: 7, code: 'test', source: 'manual',
      message: '测试信号', created_at: '14:00:00' } };
    return {};
  },
  ivHookSet: async (u) => { hooks.push(u); ivState.webhook_url = u; return { webhook_url: u }; },
  flManualResume: async (b) => {
    resumes.push(b);
    ivState = { ...ivState, active: false, signal: null, flow_hold: null };
    return { ok: true, resumed: true, label: 'L1-9' };
  },
  flStop: async () => { stops.push(1); return { ok: true, note: '已请求软停(段边界生效)' }; },
};
// 声卡桩: 用例在触发响铃前把它挂到 window 上(横幅代码运行时才看 window)
const acLog = [];
function FakeAC() {
  this.state = 'running'; this.currentTime = 0; this.destination = {}; acLog.push('new');
  this.resume = () => {};
  this.createOscillator = () => ({ type: '', frequency: { value: 0 }, connect() {},
                                   start() { acLog.push('start'); }, stop() {} });
  this.createGain = () => ({ gain: { setValueAtTime() {}, exponentialRampToValueAtTime() {} },
                             connect() {} });
}

/*__RENDER_BLOCK__*/
/*__IV_BLOCK__*/

const SIG = {           // 旧接口(12-04)的形状: 单条 signal
  active: true, webhook_url: 'http://127.0.0.1:9/h',
  signal: { id: 3, source: 'flow', bag: { label: 'L1-9', layer: 1, slot: 9 },
            reason: 'IK failed', created_at: '14:20:00',
            message: '物料 L1-9(第1层第9位, 顺位#1) 直线规划不可达,需要人工干预' },
};
const ROWS = [
  { order: 1, layer: 1, slot: 9, label: 'L1-9', cls: 'back', conf: 0.88, z_mm: 480,
    p_base: [0.1, -0.2, 0.73], reachable: true },
  { order: 2, layer: 1, slot: 10, label: 'L1-10', cls: 'back', conf: 0.85, z_mm: 481,
    p_base: [0.1, -0.2, 0.78], reachable: false, precheck_note: 'IK fail' },
];
// 新接口(/api/alerts)里的几条典型信号
const WARN = { id: 21, level: 'warn', code: 'pick_low_material', source: 'flow', arm: 'armleft',
               title: '料量不足', count: 3, created_at: '14:30:00', hold: null,
               message: '料量预警: 箱内可吸 1 袋,本轮剩余+下一轮需 2 袋(还差 1 袋)' };
const ALARM = { id: 22, level: 'alarm', code: 'pick_no_target', source: 'flow', arm: 'armleft',
                title: '无可吸目标', count: 1, created_at: '14:31:00', reason: '检测为空',
                message: '物料检测没有可吸的目标: 流水线已暂停(臂停在当前位,手上无料)',
                hold: { owner: 'flow', arm: 'armleft', action: 'rescan', waited_s: 4.2 } };
const HELD = { signal_id: 22, owner: 'flow', arm: 'armleft', action: 'rescan',
               label: '▶ 继续(重新扫描)', title: '无可吸目标',
               fix: '请补料后点继续 —— 继续后将重新扫描', waited_s: 4.2,
               message: ALARM.message, code: ALARM.code, level: 'alarm' };
let failed = 0;
async function run(name, fn) {
  toasts.length = starts.length = acks.length = hooks.length = resumes.length = stops.length = 0;
  testCalls = 0; confirmMsg = ''; confirmAns = true; ackThrow = resumeThrow = null;
  ivShownId = 0; ivHold = null; ivHasAlarm = false; alMuted = false; alAudio = null;
  newApi = true; snap = null; resumeAnswer = { ok: true, resumed: true };
  ivState = { active: false, signal: null, flow_hold: null, webhook_url: 'http://127.0.0.1:9/h' };
  delete globalThis.window;
  for (const k of ['ivBanner', 'ivResume', 'ivStop', 'ivAck']) els[k].style.display = 'none';
  els.ivBanner.className = 'iv-banner';
  els.ivMsg.textContent = els.ivSub.textContent = ''; els.ivResume.title = '';
  try { await settle(); await fn(); console.log('[PASS] ' + name); }
  catch (e) { failed++; console.log('[FAIL] ' + name + '  → ' + String(e.message).split('\n')[0]); }
}
// 点击处理函数是异步的,且内部会再发起一次不等待的轮询: 每步之后等它们跑完再断言
const tick = () => new Promise(r => setImmediate(r));
async function settle() {
  for (let i = 0; i < 6; i++) { while (ivPollBusy) await tick(); await tick(); }
}
const reset = async () => { await settle(); await ivPoll(); };   // 场景里先同步一次轮询
const click = async (el) => { await el.l.click(); await settle(); };

(async () => {
  await new Promise(r => setImmediate(r));              // 等页面加载时那次 ivPoll 跑完
  await run('F1 表格: 顺位 1 高亮;显示 位号/标号 L1-9;确认文案带标号和顺位;吸取传顺位', async () => {
    pkRenderRows(ROWS);
    assert.strictEqual(tbody.children.length, 2);
    assert.strictEqual(tbody.children[0].className, 'pk-next');
    assert.strictEqual(tbody.children[1].className, '');
    assert(tbody.children[0].innerHTML.includes('<b>L1-9</b>'), tbody.children[0].innerHTML);
    assert(tbody.children[0].innerHTML.includes('<td>9</td>'), '位号列');
    assert(tbody.children[1].innerHTML.includes('⚠ 预检不可达'));
    tbody.children[0].querySelector('.pk-go').l.click();
    assert(confirmMsg.includes('L1-9(顺位 1)') && confirmMsg.includes('原路返回'), confirmMsg);
    assert.deepStrictEqual(starts, [[1, false]]);
    tbody.children[1].querySelector('.pk-dry').l.click();
    assert.deepStrictEqual(starts[1], [2, true]);
    assert.strictEqual(els.pkBagTable.style.display, '');
  });
  await run('F2 表格: 旧后端行(无 label/slot)不报错,标号回退 L层-顺位', async () => {
    pkRenderRows([{ order: 1, layer: 0, cls: 'front', conf: 0.7, z_mm: 300, p_base: [0, 0, 0] }]);
    assert(tbody.children[0].innerHTML.includes('<b>L0-1</b>'), tbody.children[0].innerHTML);
    tbody.children[0].querySelector('.pk-go').l.click();
    assert.deepStrictEqual(starts, [[1, false]]);
  });

  // ================= 服务还是旧版(/api/alerts 404)→ 回退旧接口 =================
  await run('F3 旧后端回退: 无信号隐藏;有信号显示文案+副行(袋/层位/来源/原因);同号不重复 toast', async () => {
    newApi = false;
    await reset();
    assert.strictEqual(els.ivBanner.style.display, 'none');
    ivState = SIG;
    await reset();
    assert.strictEqual(els.ivBanner.style.display, '');
    assert.strictEqual(els.ivBanner.className, 'iv-banner alarm', els.ivBanner.className);
    assert(els.ivMsg.textContent.includes('L1-9'), els.ivMsg.textContent);
    const sub = els.ivSub.textContent;
    assert(sub.includes('袋 L1-9(第1层第9位)') && sub.includes('来源:流水线') &&
           sub.includes('原因:IK failed') && sub.includes('信号#3'), sub);
    assert.strictEqual(toasts[toasts.length - 1][1], 'error', '警报级用 error 样式提示');
    const n = toasts.length;
    await reset();
    assert.strictEqual(toasts.length, n, '同一条信号不应重复 toast');
    ivState = { ...SIG, signal: { ...SIG.signal, id: 4 } };
    await reset();
    assert.strictEqual(toasts.length, n + 1, '新信号要再 toast');
  });
  await run('F4 旧后端回退: 「已处理」用旧接口,带上当前信号 id;清掉后横幅隐藏', async () => {
    newApi = false;
    ivState = SIG;
    await reset();
    await click(els.ivAck);
    assert.deepStrictEqual(acks, [{ signal_id: 3 }]);
    await reset();
    assert.strictEqual(els.ivBanner.style.display, 'none');
    assert(toasts.some(t => t[0] === '已标记为处理完成'), JSON.stringify(toasts));
  });
  await run('F4b 新后端: 「已处理」走 /api/alerts/ack,带 signal_id', async () => {
    snap = mkSnap([{ ...ALARM, hold: null }]);
    await reset();
    await click(els.ivAck);
    assert.deepStrictEqual(acks, [{ signal_id: 22 }]);
    await reset();
    assert.strictEqual(els.ivBanner.style.display, 'none');
  });
  await run('F5 轮询/接口出错不打扰: 横幅状态保持,不抛未处理异常;非 404 的错不回退', async () => {
    const get = API.ivGet, aGet = API.alGet;
    API.alGet = async () => { throw new Error('HTTP 502'); };   // 非 404 的错也回退旧的
    ivState = SIG;
    await reset();
    assert.strictEqual(els.ivBanner.style.display, '', '新接口报错时用旧接口的数据');
    API.ivGet = async () => { throw new Error('HTTP 502'); };   // 两个都挂
    await ivPoll();                                   // 不应抛
    assert.strictEqual(els.ivBanner.style.display, '', '轮询失败时横幅保持原样');
    ackThrow = new Error('boom');
    await click(els.ivAck);                        // 只 toast,不回退到旧接口
    assert(toasts.some(t => t[0].startsWith('清除失败: boom')), JSON.stringify(toasts));
    assert.strictEqual(acks.length, 0, '非 404 不该回退旧接口');
    API.alGet = aGet; API.ivGet = get; ackThrow = null;
  });
  await run('F6 webhook: 读回/保存(去空格)/测试警报(测试按钮走的是旧端点,这里按旧后端形状读)', async () => {
    newApi = false;
    await ivHookRefresh();
    assert.strictEqual(els.ivWebhook.value, 'http://127.0.0.1:9/h');
    els.ivWebhook.value = '  http://127.0.0.1:99/cb ';
    await click(els.ivHookSave);
    assert.deepStrictEqual(hooks, ['http://127.0.0.1:99/cb']);
    await click(els.ivHookTest);
    assert.strictEqual(testCalls, 1);
    await reset();
    assert.strictEqual(els.ivBanner.style.display, '', '测试警报也要弹横幅');
    assert(els.ivSub.textContent.includes('来源:手动测试'), els.ivSub.textContent);
  });
  await run('F7 旧后端回退·流水线挂起: 显「继续」隐「已处理」;取消确认不动;确认带 signal_id 走旧放行接口', async () => {
    newApi = false;
    const HOLD = { arm: 'armleft', signal_id: 3, label: 'L1-9', waited_s: 4.2 };
    ivState = { ...SIG, flow_hold: HOLD };
    await reset();
    assert.strictEqual(els.ivBanner.style.display, '');
    assert.strictEqual(els.ivResume.style.display, '', '挂起时要显示继续按钮');
    assert.strictEqual(els.ivAck.style.display, 'none', '挂起时隐藏已处理按钮(防误消警却仍挂着)');
    assert.strictEqual(els.ivResume.textContent, '▶ 继续(跳过这袋)');
    assert.strictEqual(els.ivStop.style.display, '', '流水线挂起给「停止」');
    assert(els.ivSub.textContent.includes('已暂停 4.2s'), els.ivSub.textContent);
    confirmAns = false;
    await click(els.ivResume);
    assert.strictEqual(resumes.length, 0, '取消确认不放行');
    assert(confirmMsg.includes('L1-9') && confirmMsg.includes('手已离开'), confirmMsg);
    confirmAns = true;
    await click(els.ivResume);
    assert.deepStrictEqual(resumes, [{ signal_id: 3 }]);
    assert(toasts.some(t => t[0] === '已继续: 跳过这袋'), JSON.stringify(toasts));
    await reset();
    assert.strictEqual(els.ivBanner.style.display, 'none');
  });
  await run('F8 挂起但信号已被外部消警: 横幅仍出现并给「继续」,不锁死流水线', async () => {
    newApi = false;
    ivState = { active: false, signal: null, webhook_url: '',
                flow_hold: { arm: 'armleft', signal_id: 8, label: 'L2-3', waited_s: 9 } };
    await reset();
    assert.strictEqual(els.ivBanner.style.display, '');
    assert.strictEqual(els.ivResume.style.display, '');
    assert.strictEqual(els.ivAck.style.display, 'none');
    assert.strictEqual(els.ivMsg.textContent, '有环节暂停中,等人工处理');
    assert(els.ivResume.title.includes('L2-3'), '按钮提示里点名是哪一袋: ' + els.ivResume.title);
  });

  // ================= 新后端(/api/alerts): 两级 / 多条 / 各类继续 / 停止 / 响铃 =================
  await run('G1 预警(黄): 不停机 —— 黄底⚠️、「知道了」、没有继续/停止、不用 error 样式;副行带第几次提醒', async () => {
    snap = mkSnap([WARN]);
    await reset();
    assert.strictEqual(els.ivBanner.style.display, '');
    assert.strictEqual(els.ivBanner.className, 'iv-banner warn', els.ivBanner.className);
    assert.strictEqual(els.ivIco.textContent, '⚠️');
    assert.strictEqual(els.ivAck.style.display, '');
    assert.strictEqual(els.ivAck.textContent, '✔ 知道了');
    assert.strictEqual(els.ivResume.style.display, 'none');
    assert.strictEqual(els.ivStop.style.display, 'none');
    assert(els.ivMsg.textContent.startsWith('料量预警'), els.ivMsg.textContent);
    assert(els.ivSub.textContent.includes('第 3 次提醒'), els.ivSub.textContent);
    assert.notStrictEqual(toasts[toasts.length - 1][1], 'error', '预警不该用 error 样式');
    await click(els.ivAck);                       // 知道了: 只清这一条
    assert.deepStrictEqual(acks, [{ signal_id: 21 }]);
  });
  await run('G2 警报+预警并存: 显示最严重的那条,副行摘要其余;暂停中的给专属「继续」和「停止」', async () => {
    snap = mkSnap([{ ...ALARM }, WARN], [HELD]);
    await reset();
    assert.strictEqual(els.ivBanner.className, 'iv-banner alarm');
    assert(els.ivMsg.textContent.includes('没有可吸的目标'), els.ivMsg.textContent);
    const sub = els.ivSub.textContent;
    assert(sub.includes('原因:检测为空') && sub.includes('已暂停 4.2s'), sub);
    assert(sub.includes('另有 1 条') && sub.includes('料量预警'), sub);
    assert.strictEqual(els.ivResume.textContent, '▶ 继续(重新扫描)');
    assert.strictEqual(els.ivStop.style.display, '');
    assert.strictEqual(els.ivAck.style.display, 'none');
  });
  await run('G3 无可吸目标: 确认框写明放行前做什么(补料)和注意手;按暂停信号的 id 放行;提示语=重新扫描', async () => {
    snap = mkSnap([ALARM], [HELD]);
    await reset();
    confirmAns = false;
    await click(els.ivResume);
    assert.strictEqual(resumes.length, 0);
    assert(confirmMsg.includes('请补料') && confirmMsg.includes('手已离开'), confirmMsg);
    confirmAns = true;
    await click(els.ivResume);
    assert.deepStrictEqual(resumes, [{ signal_id: 22 }]);
    assert(toasts.some(t => t[0] === '已继续: 重新扫描'), JSON.stringify(toasts));
  });
  await run('G4 启动被拦的「重新启动」: 按钮文字照后端;不是流水线在跑 → 不给「停止」', async () => {
    snap = mkSnap([{ id: 31, level: 'alarm', code: 'cutter_unreachable', source: 'flow',
                     title: '启动被拦', count: 1, created_at: '15:00:00',
                     message: '裁剪机构不可控,流水线未启动(机械臂未动)',
                     hold: { owner: 'flow_restart', action: 'restart', since: 0 } }],
                 [{ signal_id: 31, owner: 'flow_restart', action: 'restart',
                    label: '▶ 重新启动流水线', title: '启动被拦',
                    fix: '继续 = 按上次的启动参数重新启动流水线。', waited_s: 0 }]);
    await reset();
    assert.strictEqual(els.ivResume.textContent, '▶ 重新启动流水线');
    assert.strictEqual(els.ivStop.style.display, 'none');
    await click(els.ivResume);
    assert.deepStrictEqual(resumes, [{ signal_id: 31 }]);
    assert(toasts.some(t => t[0] === '已继续: 重新启动流水线'), JSON.stringify(toasts));
  });
  await run('G5 放行被拒(机构还在动等): 提示后端给的原因,不走成功提示', async () => {
    snap = mkSnap([ALARM], [HELD]);
    resumeAnswer = { ok: true, resumed: false,
                     note: '裁剪机构还有动作在执行: 等它停住(或先发全停)再点继续' };
    await reset();
    await click(els.ivResume);
    const t = toasts[toasts.length - 1];
    assert.strictEqual(t[1], 'error');
    assert(t[0].includes('还有动作在执行'), JSON.stringify(toasts));
    assert.strictEqual(els.ivBanner.style.display, '', '横幅还在');
    assert.strictEqual(resumes.length, 1, '这是真被拒(机构还在动): 不该改走直连流水线的接口');
  });
  await run('G10 告警中心没把放行送到(回『流水线当前没有在等人工处理』): 自动改走直连流水线的接口,照样放行', async () => {
    // 12-10 事故: 单动作试跑把恢复入口顶掉后,横幅「继续」点了就是这个回答
    snap = mkSnap([ALARM], [HELD]);
    resumeAnswer = { ok: true, resumed: false, note: '流水线当前没有在等人工处理' };
    await reset();
    await click(els.ivResume);
    assert.deepStrictEqual(resumes, [{ signal_id: 22 }, { signal_id: 22 }],
                           '先走告警中心,没放行 → 再直连流水线,带同一个 signal_id');
    assert(toasts.some(t => t[0] === '已继续: 重新扫描'), JSON.stringify(toasts));
  });
  await run('G11 非流水线挂起(启动被拦的重新启动)没有直连可退: 没放行就如实提示', async () => {
    snap = mkSnap([{ id: 31, level: 'alarm', code: 'cutter_unreachable', source: 'flow',
                     title: '启动被拦', count: 1, created_at: '15:00:00', message: 'x',
                     hold: { owner: 'flow_restart', action: 'restart', since: 0 } }],
                 [{ signal_id: 31, owner: 'flow_restart', action: 'restart',
                    label: '▶ 重新启动流水线', title: '启动被拦', fix: '继续 = 重新启动。', waited_s: 0 }]);
    resumeAnswer = { ok: true, resumed: false, note: '环节 flow_restart 没有登记恢复入口,无法放行' };
    await reset();
    await click(els.ivResume);
    assert.deepStrictEqual(resumes, [{ signal_id: 31 }], '只走告警中心一次');
    assert(toasts.some(t => t[1] === 'error' && t[0].includes('没有登记恢复入口')), JSON.stringify(toasts));
  });
  await run('G6 放行接口报非 404 错误: 提示失败,不回退旧接口重复放行', async () => {
    snap = mkSnap([ALARM], [HELD]);
    resumeThrow = new Error('boom');
    await reset();
    await click(els.ivResume);
    assert(toasts.some(t => t[0].startsWith('继续失败: boom')), JSON.stringify(toasts));
    assert.strictEqual(resumes.length, 0);
  });
  await run('G7 「停止」: 先确认;取消不发,确认才停流水线', async () => {
    snap = mkSnap([ALARM], [HELD]);
    await reset();
    confirmAns = false;
    await click(els.ivStop);
    assert.strictEqual(stops.length, 0, '取消确认不停止');
    assert(confirmMsg.includes('停止流水线'), confirmMsg);
    confirmAns = true;
    await click(els.ivStop);
    assert.strictEqual(stops.length, 1);
  });
  await run('G8 响铃: 警报响(三短声)、预警不响;静音后不响、再点恢复;没有声卡环境不抛', async () => {
    const beep = intervals.map(x => x[0]).find(fn => fn.name === '' && String(fn).includes('ivHasAlarm'));
    assert(beep, '没找到响铃定时器');
    snap = mkSnap([WARN]);
    await reset();
    beep();                                          // 预警: 不建声卡
    assert.strictEqual(acLog.length, 0);
    snap = mkSnap([ALARM], [HELD]);
    await reset();
    beep();                                          // 无 window(离线/不支持): 不抛
    globalThis.window = { AudioContext: FakeAC };
    beep();
    assert.strictEqual(acLog.filter(x => x === 'start').length, 3, '一串三短声');
    await click(els.ivSound);                     // 静音
    assert.strictEqual(alMuted, true);
    assert.strictEqual(els.ivSound.textContent, '🔇');
    const n = acLog.length;
    beep();
    assert.strictEqual(acLog.length, n, '静音后不响');
    await click(els.ivSound);                     // 恢复
    assert.strictEqual(alMuted, false);
    assert.strictEqual(els.ivSound.textContent, '🔊');
    assert(acLog.length > n, '恢复后立刻试铃一声');
  });
  await run('G9 轮询节拍: 2s 一次(响铃 4s 一次)', async () => {
    const ms = intervals.map(x => x[1]);
    assert(ms.includes(2000) && ms.includes(4000), JSON.stringify(ms));
  });
  if (failed) process.exit(1);
})().catch(e => { console.error(e); process.exit(2); });
"""


def run_node(node, src, render_block, iv_block):
    harness = (src.replace("/*__RENDER_BLOCK__*/", render_block)
                  .replace("/*__IV_BLOCK__*/", iv_block))
    return subprocess.run([node, "-e", harness], capture_output=True, text=True)


MUTANTS = [
    ("自检1: 去掉 ack 的 signal_id 的坏版本被 F4b 抓到",
     "API.alAck(ivShownId ? { signal_id: ivShownId } : {})", "API.alAck({})", "[FAIL] F4b"),
    ("自检2: 去掉放行的 signal_id 的坏版本被 G3 抓到",
     "API.alResume(h ? { signal_id: h.signal_id } : {})", "API.alResume({})", "[FAIL] G3"),
    ("自检3: 不按级别换配色(预警也显示成红色)的坏版本被 G1 抓到",
     "el.className = 'iv-banner ' + level;", "el.className = 'iv-banner';", "[FAIL] G1"),
    ("自检4: 去掉旧接口回退的坏版本被 F3 抓到",
     "try { return await API.alGet(); } catch (e) { return API.ivGet(); }",
     "try { return await API.alGet(); } catch (e) { throw e; }", "[FAIL] F3"),
    ("自检6: 去掉『告警中心没送到就直连流水线』回退的坏版本被 G10 抓到",
     "r = await API.flManualResume({ signal_id: h.signal_id });   // 直连常驻流水线",
     "r = r;   // 坏版本: 不回退", "[FAIL] G10"),
    ("自检5: 暂停中也给点「已处理」的坏版本被 F7 抓到",
     "document.getElementById('ivAck').style.display = ivHold ? 'none' : '';",
     "document.getElementById('ivAck').style.display = '';", "[FAIL] F7"),
]


def main():
    node = find_node()
    if not node:
        print("SKIP: 找不到 node(VS Code/Cursor 远程 server 自带的那个)")
        return 0
    js = APP_JS.read_text(encoding="utf-8")
    html = INDEX_HTML.read_text(encoding="utf-8")

    missing = [i for i in ("ivBanner", "ivMsg", "ivSub", "ivAck", "ivResume", "ivStop",
                           "ivIco", "ivSound", "ivWebhook", "ivHookSave", "ivHookTest",
                           "pkPerLayer", "pkLayerMm", "pkBagTable")
               if f'id="{i}"' not in html]
    print(("[PASS] index.html 横幅/物料检测页元素 id 齐全" if not missing
           else f"[FAIL] index.html 缺 id: {missing}"))
    ok_html = not missing
    # 页面引用的 app.js 版本号不能是"横幅逻辑还缺东西"的那些旧值(浏览器可能用着缓存)。
    # 只列已知旧值、不做大小比较: 别的功能也提版本号,名字里带的词按字典序排在
    # 前后都有可能,拿 >= 比会逼着别人绕着起名(12-10 另一个会话差点撞上)。
    # 改了横幅逻辑时: 把当时的版本号加进 STALE_JS_TAGS,再提一个新的。
    import re
    STALE_JS_TAGS = {
        "20261209-stall",        # 横幅改造之前
        "20261209-alerts",       # 有两级横幅,缺「放行没送到就直连流水线」的回退
        "20261210-twolevel2",    # 同上
    }
    m = re.search(r'app\.js\?v=([^"\']+)"', html)
    ver = m.group(1) if m else ""
    ver_ok = bool(ver) and ver not in STALE_JS_TAGS
    print(("[PASS] index.html 的 app.js 版本号不是已知旧值(浏览器不会用旧横幅逻辑)"
           if ver_ok else f"[FAIL] index.html 的 app.js 版本号是已知旧值({ver!r}): 横幅逻辑改过,要提版本号"))
    ok_html = ok_html and ver_ok
    css_ok = ".iv-banner.warn" in (WEB / "static" / "style.css").read_text(encoding="utf-8")
    print(("[PASS] style.css 有预警(黄)配色" if css_ok else "[FAIL] style.css 缺 .iv-banner.warn"))
    ok_html = ok_html and css_ok
    for key in ("wait_no_target:", "wait_alert:"):
        if key not in js:
            print(f"[FAIL] app.js 相位名映射缺 {key}")
            ok_html = False
    if ok_html:
        print("[PASS] app.js 相位名映射含 无可吸目标/故障挂起")

    s1 = js.index("function pkRenderRows(rows) {")
    e1 = js.index("document.getElementById('pkScan')", s1)
    s2 = js.index("// ===== 告警中心(全局横幅) =====")
    e2 = js.index("ivHookRefresh();", s2) + len("ivHookRefresh();")
    render, iv = js[s1:e1], js[s2:e2]

    r = run_node(node, HARNESS, render, iv)
    print(r.stdout.rstrip())
    if r.returncode not in (0, 1):
        print(r.stderr.rstrip()[-1500:])
    ok = r.returncode == 0 and ok_html

    for name, old, new, expect in MUTANTS:
        assert iv.count(old) == 1, f"自检替换没命中/不唯一({iv.count(old)}): {old[:50]}"
        r2 = run_node(node, HARNESS, render, iv.replace(old, new))
        caught = r2.returncode == 1 and expect in r2.stdout
        print(("[PASS] " + name if caught
               else f"[FAIL] {name}: 坏版本没被抓到 rc={r2.returncode}\n{r2.stdout}{r2.stderr}"))
        ok = ok and caught
    print("\n" + ("ALL PASS" if ok else "FAILED"))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
