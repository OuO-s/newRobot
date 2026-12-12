#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""B4 分层放料(2026-12-10)前端逻辑回归:把 app.js 里相关的代码段截出来,在 node 里
用"会解析 innerHTML 的迷你 DOM"真跑 —— 渲染出的按钮/复选框可以真点,验证请求体里的
bin/level 与提示文字(语法编译抓不了回调里一跑就炸、也抓不了"高位点被记进原点位列")。

覆盖(语义=2026-12-10 定稿: 原点位=高位/默认,新加的那套=第 1 次低位): B4 动作块里
『分层放料』子块排在原点位两列之前(开关回填 + 两列低位点)、旧后端(引入前的、
或 12-10 上午那版)不出控件、按仓开关勾选即保存、低位列的加点/删末点/清空/覆盖/
删除/移动/中点/等待/试跑都带 low:true 而原点位列为 low:false(且不再带 level)、
动作列表里的只读标注、index.html 版本号与面板灰字。
自带对照: 把层号属性改坏的版本必须被对应用例抓到。
node 本机没有全局安装,用 VS Code / Cursor 远程 server 自带的那个。
用法: python3 tests/test_two_level_front.py [app.js 路径 [index.html 路径]](缺省=线上文件)"""
import glob
import os
import re
import shutil
import subprocess
import sys
from pathlib import Path

WEB = Path(__file__).resolve().parents[1]
APP_JS = Path(sys.argv[1]) if len(sys.argv) > 1 else WEB / "static" / "app.js"
INDEX_HTML = Path(sys.argv[2]) if len(sys.argv) > 2 else WEB / "static" / "index.html"


# 版本号只要不是"这次改 app.js 之前的旧值"即可 —— 不钉死具体名字(别的功能也会提版本号,
# 钉死的话别人一提版本号这里就红);改了这个脚本覆盖到的 app.js 逻辑时,把当时的旧版本号
# 加进集合,再提一个新的。
STALE_JS = {"20261209-alerts", "20261210-twolevel", "20261210-twolevel2",
                "20261210-linear", "20261210-straight", "20261211-avoidgate"}


def find_node():
    c = [shutil.which("node")]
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
    i0 = src.find(begin)
    i1 = src.find(end, i0 + len(begin)) if i0 >= 0 else -1
    if i0 < 0 or i1 < 0:
        raise SystemExit(f"app.js 里找不到代码段标记: {begin!r} … {end!r}")
    return src[i0:i1]


API_NAMES = ("flWpAdd", "flWpDelLast", "flWpOverwrite", "flWpMove", "flCenterMark",
             "flWpWait", "flWpClear", "flConfigGet", "flConfigSet", "flPlay")
LEVELLED = ("flWpAdd", "flWpDelLast", "flWpOverwrite", "flWpMove", "flCenterMark",
            "flWpWait", "flWpClear", "flPlay")       # 请求体带 low 的那 8 个
BLOCK = ("// ---- 双仓示教(右臂 B3/B4/B5)", "document.getElementById('flActsLeft')")

HARNESS = r"""
// 由 tests/test_two_level_front.py 拼接执行: 迷你 DOM + app.js 的相关代码段 + 场景
const assert = require('assert');

// ---------- 迷你 DOM: innerHTML 解析成子树,带 dataset / classList / closest / querySelectorAll ----------
const ATTR_RE = /([\w:-]+)(?:="([^"]*)")?/g;
const TOK = /<\/([\w-]+)\s*>|<([\w-]+)((?:\s+[\w:-]+(?:="[^"]*")?)*)\s*(\/?)>|([^<]+)/g;
const VOID = ['input', 'br', 'img', 'hr', 'meta', 'link'];
const camelize = k => k.replace(/-([a-z])/g, (_, c) => c.toUpperCase());
function matches(el, sel) {
  const m = sel.match(/^\[([\w-]+)(?:="([^"]*)")?\]$/);
  if (m) {
    const v = m[1].startsWith('data-') ? el.dataset[camelize(m[1].slice(5))] : el[m[1]];
    return m[2] === undefined ? v !== undefined : String(v) === m[2];
  }
  return sel.startsWith('.') ? el._cls.has(sel.slice(1)) : el.tag === sel;
}
function mkEl(tag) {
  // nodes = 按顺序的子节点(元素或文本串) —— 文字与子元素的先后要保真(标注文案的断言靠它)
  const el = { tag, nodes: [], _l: {}, style: {}, dataset: {}, _html: '',
               value: '', title: '', type: '', id: '', checked: false, disabled: false,
               _cls: new Set(), parentNode: null };
  Object.defineProperty(el, 'children', { get: () => el.nodes.filter(n => typeof n !== 'string') });
  Object.defineProperty(el, 'className', {
    get: () => [...el._cls].join(' '),
    set: v => { el._cls = new Set(String(v).split(/\s+/).filter(Boolean)); } });
  el.classList = { contains: c => el._cls.has(c), add: c => el._cls.add(c),
                   remove: c => el._cls.delete(c) };
  Object.defineProperty(el, 'innerHTML', {
    get: () => el._html,
    set(v) { el._html = v; el.nodes = []; parseInto(el, v); } });
  Object.defineProperty(el, 'textContent', {
    get: () => el.nodes.map(n => typeof n === 'string' ? n : n.textContent).join(''),
    set(v) { el.nodes = [String(v)]; } });
  el.appendChild = c => { el.nodes.push(c); c.parentNode = el; return c; };
  el.addEventListener = (ev, fn) => { (el._l[ev] = el._l[ev] || []).push(fn); };
  el.closest = sel => { for (let n = el; n; n = n.parentNode) if (matches(n, sel)) return n;
                        return null; };
  el.querySelectorAll = sel => {
    const out = [];
    const walk = n => n.children.forEach(c => { if (matches(c, sel)) out.push(c); walk(c); });
    walk(el);
    return out;
  };
  el.querySelector = sel => el.querySelectorAll(sel)[0] || null;
  return el;
}
function parseInto(parent, html) {
  const stack = [parent];
  let m;
  TOK.lastIndex = 0;
  while ((m = TOK.exec(html))) {
    if (m[1]) {
      if (stack.length > 1) stack.pop();
    } else if (m[2]) {
      const el = mkEl(m[2]);
      let a;
      ATTR_RE.lastIndex = 0;
      while ((a = ATTR_RE.exec(m[3]))) {
        const k = a[1], v = a[2];                  // a[0] 是整段匹配
        if (k === 'class') el.className = v;
        else if (k.startsWith('data-')) el.dataset[camelize(k.slice(5))] = v;
        else el[k] = v === undefined ? true : v;      // checked/disabled 这类布尔属性
      }
      stack[stack.length - 1].appendChild(el);
      if (!m[4] && !VOID.includes(m[2])) stack.push(el);
    } else if (m[5]) {
      const top = stack[stack.length - 1].nodes;
      if (top.length && typeof top[top.length - 1] === 'string') top[top.length - 1] += m[5];
      else top.push(m[5]);
    }
  }
}
const REG = {};
const document = { getElementById: id => REG[id] || null, createElement: tag => mkEl(tag) };

// ---------- 桩: 网络 / 提示 ----------
const posts = [], gets = [], toasts = [], confirms = [], prompts = [];
let CFG = null, confirmAns = true, promptAns = '1.5', refreshed = 0, polled = 0;
const post = async (url, body) => {
  posts.push([url, JSON.parse(JSON.stringify(body || {}))]); return { ok: true, count: 7 }; };
const fetch = async url => { gets.push(url); return { ok: true, status: 200, json: async () => CFG }; };
const toast = (m, t) => toasts.push([m, t]);
const confirm = m => { confirms.push(m); return confirmAns; };
const prompt = (m, d) => { prompts.push([m, d]); return promptAns; };
const flRefresh = async () => { refreshed++; };
const flPoll = async () => { polled++; };
const reset = () => { for (const a of [posts, gets, toasts, confirms, prompts]) a.length = 0;
                      refreshed = polled = 0; confirmAns = true; promptAns = '1.5'; };

/*__API__*/
/*__BLOCK__*/

// ============================ 场景 ============================
let failed = 0;
async function run(name, verify) {
  reset();
  try { await verify(); console.log('[PASS] ' + name); }
  catch (e) { failed++; console.log('[FAIL] ' + name + '  → ' + String(e.message).split('\n')[0]); }
}
const wp = (x, extra) => ({ joints_deg: [x, 0, 0, 0, 0, 0, 0], created: '2026-12-10 10:00:00',
                            end_pose: { position: [x / 1000, 0, 0], orientation: [0, 0, 0, 1] },
                            ...(extra || {}) });
const act = (wps, bins) => ({ title: 't', waypoints: wps, speed: null, vacuum: null,
                              ...(bins ? { bins } : {}) });
// o.old = 引入前的后端(配置里没有 two_level/low);o.v1 = 12-10 上午那版后端(有 two_level+high、
// 没有 low);tl/tr = 左/右仓开关;lowL/lowR = 低位路点(第 1 次);bins=false 双仓停用
function cfg(o = {}) {
  const b4bins = o.old ? { split: 0, tail: [wp(30)] }
    : o.v1 ? { split: 0, tail: [wp(30)], high: { L: [], R: [] } }
           : { split: 0, tail: [wp(30)], low: { L: o.lowL || [], R: o.lowR || [] } };
  return {
    cutter: { enabled: o.cutter !== false, middle_revs: 10 },
    gate: { mode: 'startup' }, safety: {},
    arms: {
      armleft: { actions: { A1_transfer: { waypoints: [] }, A2_place: { waypoints: [] } },
                 align: {} },
      armright: {
        actions: { B0_pre: act([]), B1_approach: act([]), B2_pick: act([wp(1)]),
                   B3_transfer: act([wp(10), wp(11), wp(12)], { split: 2, tail: [wp(13)] }),
                   B4_place: { ...act([wp(20)], b4bins), title: 'B4 放料仓: 下降放料' },
                   B5_extra: act([wp(60)], { split: 0, tail: [wp(61), wp(62)] }) },
        bins: o.old ? { enabled: true, rounds_per: 2, only: 'auto' }
                    : { enabled: o.bins !== false, rounds_per: 2, only: 'auto',
                        two_level: { L: !!o.tl, R: !!o.tr } },
        align: {}, align2: {}, post_grippers: {},
      },
    },
  };
}
function render(c) {
  CFG = { config: c };          // /api/flow/config 的载荷形状
  const el = mkEl('div');
  REG.flActsRight = el;
  flRenderActions('armright', 'flActsRight', { config: c, post_grip_slots: {} });
  return el;
}
// low=undefined 不筛;true/false 按 data-low 取(原点位列的按钮是 data-low="0")
const btns = (el, op, bin, low, name = 'B4_place') =>
  el.querySelectorAll('[data-op="' + op + '"]').filter(b => b.dataset.act === name
    && (bin === undefined || b.dataset.bin === bin)
    && (low === undefined || b.dataset.low === (low ? '1' : '0')));
const click = (b, type = 'click') => flHandleAction({ type, target: b });
const txt = el => el.textContent.replace(/\s+/g, ' ');
// B4 整块 = 原点位左列的条 → 面板 → 两列 → 整块
const b4box = el => btns(el, 'add', 'L', false)[0].closest('div').parentNode.parentNode.parentNode;

(async () => {
  // ---- F1 新后端: B4 块 = 头 → 📶分层放料子块 → 🔗共享段 → 高位(原点位)两列 ----
  await run('F1a 新后端·两仓都没勾: 子块在最前;低位两列 + 高位两列;B3/B5 没有低位列', async () => {
    const el = render(cfg());
    assert.deepStrictEqual(btns(el, 'add', 'L', false).length, 1);
    assert.deepStrictEqual([btns(el, 'add', 'R', false).length, btns(el, 'add', 'L', true).length,
                            btns(el, 'add', 'R', true).length], [1, 1, 1]);
    assert.strictEqual(el.querySelectorAll('[data-op="twolevel"]').length, 2);
    for (const n of ['B3_transfer', 'B5_extra'])
      assert.deepStrictEqual(btns(el, 'add', 'L', true, n), [], n + ' 不该有低位列');
    const kids = b4box(el).children.map(k => txt(k).slice(0, 12));
    assert.deepStrictEqual(kids.length, 4);
    assert(kids[1].includes('分层放料') && kids[2].includes('共享段') && kids[3].includes('左仓(料仓1)'),
      JSON.stringify(kids));
  });
  await run('F1b 列标题: 低位两列「⬇ …·第 1 次(低位)」,高位两列「… · 高位(默认)」;开关未勾', async () => {
    const el = render(cfg());
    const titles = b4box(el).querySelectorAll('b').map(b => b.textContent);
    const DA = '⬇', LA = '⬅', RA = '➡';
    assert(titles.includes(DA + ' 左仓·第 1 次(低位)') && titles.includes(DA + ' 右仓·第 1 次(低位)'),
      JSON.stringify(titles));
    assert(titles.includes(LA + ' 左仓(料仓1) · 高位(默认)') &&
           titles.includes(RA + ' 右仓(料仓2) · 高位(默认)'), JSON.stringify(titles));
    assert(!txt(b4box(el)).includes('第 2 次(高位)'), '旧文案不该再出现');
    const cbs = el.querySelectorAll('[data-op="twolevel"]');
    assert.deepStrictEqual(cbs.map(c => [c.dataset.bin, c.checked]), [['L', false], ['R', false]]);
  });
  await run('F1c 勾选状态回填: 配置里左仓开/右仓关 → 左勾右不勾', async () => {
    const cbs = render(cfg({ tl: true })).querySelectorAll('[data-op="twolevel"]');
    assert.deepStrictEqual(cbs.map(c => [c.dataset.bin, c.checked]), [['L', true], ['R', false]]);
  });
  await run('F1d 低位列有路点: 行内按钮 data-low="1",原点位列的路点行是 "0";首末点移动限制照常',
    async () => {
      const el = render(cfg({ lowL: [wp(40)], lowR: [wp(50), wp(51)] }));
      assert.deepStrictEqual(btns(el, 'wpdel', 'R', true).map(b => [b.dataset.index, b.dataset.low]),
                             [['0', '1'], ['1', '1']]);
      assert.deepStrictEqual(btns(el, 'wpdel', 'R', false).map(b => [b.dataset.index, b.dataset.low]),
                             [['0', '0']]);
      assert.strictEqual(el.querySelectorAll('[data-op="wpmv"]').filter(b => b.dataset.low === '1'
        && b.dataset.bin === 'R' && b.disabled).length, 2);
      // 低位左列 1 点(条上 4 + 行内 6)+ 低位右列 2 点(4 + 12)
      assert.deepStrictEqual(el.querySelectorAll('[data-low="1"]').length, 26);
      assert([...el.querySelectorAll('[data-low]')].every(b => b.dataset.low === '0' || b.dataset.low === '1'));
    });
  // ---- F2 旧后端两种形态: 不出任何控件 ----
  for (const [tag, o] of [['引入前的后端(没有 two_level/low)', { old: true }],
                          ['12-10 上午那版后端(有 two_level+high、没有 low)', { v1: true }]]) {
    await run('F2 ' + tag + ': 只留一行「需重启到新版」,没有开关、没有低位列', async () => {
      const el = render(cfg(o));
      assert.strictEqual(el.querySelectorAll('[data-op="twolevel"]').length, 0);
      assert.deepStrictEqual(btns(el, 'add', 'L', true), []);
      assert.deepStrictEqual(btns(el, 'add', 'L', false).length, 1, '原点位两列照常');
      assert(txt(el).includes('分层放料') && txt(el).includes('网页服务重启到新版'));
      await click(btns(el, 'add', 'R', false)[0]);       // 原点位按钮: 请求体 low:false、不带 level
      assert.deepStrictEqual(posts, [['/api/flow/teach/waypoint',
                                      { arm: 'armright', action: 'B4_place', bin: 'R', low: false }]]);
    });
  }
  // ---- F3 按仓开关: 勾选即保存 ----
  await run('F3a 勾左仓: POST {armright:{bins:{two_level:{L:true,R:false}}}} + 提示 + 刷新', async () => {
    const el = render(cfg());
    const cb = el.querySelectorAll('[data-op="twolevel"]').find(c => c.dataset.bin === 'L');
    cb.checked = true;
    await click(cb, 'change');
    assert.deepStrictEqual(posts, [['/api/flow/config',
                                    { armright: { bins: { two_level: { L: true, R: false } } } }]]);
    assert(toasts[0][0].includes('左仓分层放料已启用'));
    assert.strictEqual(refreshed, 1);
  });
  await run('F3b 两个仓一起写;只有 change 事件才存', async () => {
    const el = render(cfg({ tr: true }));
    const cbs = el.querySelectorAll('[data-op="twolevel"]');
    cbs.find(c => c.dataset.bin === 'L').checked = true;
    await click(cbs.find(c => c.dataset.bin === 'R'), 'click');
    assert.strictEqual(posts.length, 0);
    await click(cbs.find(c => c.dataset.bin === 'R'), 'change');
    assert.deepStrictEqual(posts[0][1], { armright: { bins: { two_level: { L: true, R: true } } } });
    cbs.find(c => c.dataset.bin === 'L').checked = false;
    await click(cbs.find(c => c.dataset.bin === 'L'), 'change');
    assert.deepStrictEqual(posts[1][1], { armright: { bins: { two_level: { L: false, R: true } } } });
    assert(toasts[1][0].includes('左仓分层放料已停用'), JSON.stringify(toasts));
  });
  // ---- F4 低位列的按钮: 请求体 low:true;原点位列 low:false ----
  await run('F4a 加点: 低位左列 / 原点位右列 / B3 的加点(原点位=low:false)', async () => {
    const el = render(cfg({ lowL: [wp(40), wp(41)], lowR: [wp(50), wp(51)] }));
    await click(btns(el, 'add', 'L', true)[0]);
    await click(btns(el, 'add', 'R', false)[0]);
    await click(btns(el, 'add', undefined, false, 'B3_transfer')[0]);
    assert.deepStrictEqual(posts, [
      ['/api/flow/teach/waypoint', { arm: 'armright', action: 'B4_place', bin: 'L', low: true }],
      ['/api/flow/teach/waypoint', { arm: 'armright', action: 'B4_place', bin: 'R', low: false }],
      ['/api/flow/teach/waypoint', { arm: 'armright', action: 'B3_transfer', bin: 'L', low: false }]]);
    assert(toasts[0][0].includes('『第 1 次(低位)』路点') && toasts[1][0] === '已加右仓尾段路点(共 7 点)',
      JSON.stringify(toasts));
  });
  await run('F4b 删末点: 低位列按该仓低位表算序号;原点位列照旧(右仓尾段/左仓 waypoints);'
            + '低位表空只提示', async () => {
    const el = render(cfg({ lowR: [wp(50), wp(51), wp(52)] }));   // 左仓低位是空的
    await click(btns(el, 'del', 'R', true)[0]);
    await click(btns(el, 'del', 'L', false)[0]);
    await click(btns(el, 'del', 'R', false)[0]);
    assert.deepStrictEqual(posts.map(p => [p[0].split('/').pop(), p[1].index, p[1].bin, p[1].low]),
                           [['delete', 2, 'R', true], ['delete', 0, 'L', false], ['delete', 0, 'R', false]],
                           JSON.stringify(posts));
    reset();
    await click(btns(el, 'del', 'L', true)[0]);
    assert.strictEqual(posts.length, 0);
    assert.deepStrictEqual(toasts, [['没有路点', '']]);
  });
  await run('F4c 清空: 低位列要确认且写明「高位原点位不动」;点取消不发请求', async () => {
    const el = render(cfg({ lowL: [wp(40)] }));
    await click(btns(el, 'clear', 'L', true)[0]);
    assert.deepStrictEqual(posts, [['/api/flow/teach/clear',
                                    { arm: 'armright', action: 'B4_place', bin: 'L', low: true }]]);
    assert(confirms[0].includes('B4_place') && confirms[0].includes('『第 1 次(低位)』路点?(高位原点位不动)'),
      confirms[0]);
    reset();
    confirmAns = false;
    await click(btns(el, 'clear', 'R', true)[0]);
    assert.strictEqual(posts.length, 0);
  });
  await run('F4d 覆盖/删除/移动/中点/等待: 低位右列点1 的请求全部带 bin=R, low=true, index=0',
    async () => {
      const el = render(cfg({ lowR: [wp(50), wp(51)] }));
      await click(btns(el, 'wpow', 'R', true)[0]);
      await click(btns(el, 'wpdel', 'R', true)[0]);
      await click(btns(el, 'wpmv', 'R', true).find(b => b.dataset.offset === '1'));
      await click(btns(el, 'wpc', 'R', true)[0]);
      await click(btns(el, 'wpw', 'R', true)[0]);
      assert.deepStrictEqual(posts.map(p => [p[0].split('/').pop(), p[1]]), [
        ['overwrite', { arm: 'armright', action: 'B4_place', index: 0, bin: 'R', low: true }],
        ['delete', { arm: 'armright', action: 'B4_place', index: 0, bin: 'R', low: true }],
        ['move', { arm: 'armright', action: 'B4_place', index: 0, offset: 1, bin: 'R', low: true }],
        ['center_mark', { arm: 'armright', action: 'B4_place', index: 0, center: true, bin: 'R', low: true }],
        ['wait', { arm: 'armright', action: 'B4_place', index: 0, seconds: 1.5, bin: 'R', low: true }]],
        JSON.stringify(posts));
      const RL = '➡右仓『第 1 次(低位)』';
      assert(confirms[0] === '用当前臂位姿覆盖 B4_place 的' + RL + '的点1?(其余点不动)', confirms[0]);
      assert(confirms[1] === '删除 B4_place 的' + RL + '的点1?', confirms[1]);
    });
  await run('F4e 试跑: 低位右列 → play {bin:R, low:true} + 提示带「右仓·第 1 次(低位)」;'
            + '原点位左列 → {bin:L, low:false}', async () => {
    const el = render(cfg());
    await click(btns(el, 'play', 'R', true)[0]);
    await click(btns(el, 'play', 'L', false)[0]);
    assert.deepStrictEqual(posts, [
      ['/api/flow/action/play', { arm: 'armright', action: 'B4_place', bin: 'R', low: true }],
      ['/api/flow/action/play', { arm: 'armright', action: 'B4_place', bin: 'L', low: false }]]);
    assert(toasts[0][0] === '试跑启动(➡右仓·第 1 次(低位))(段间可停)', toasts[0][0]);
    assert(toasts[1][0] === '试跑启动(段间可停)', toasts[1][0]);
    assert.strictEqual(polled, 2);
  });
  // ---- F5 动作列表里的只读标注 ----
  const after = (c, name = 'B4_place', arm = 'armright') => {
    const o = mkEl('div');
    flAppendAfter(o, arm, name, { config: c, post_grip_slots: {} }, {});
    return o.children;
  };
  await run('F5a 左仓勾、右仓没勾: B4 卡后有标注,左仓写走法、右仓写未启用;排在「松爪」之前',
    async () => {
      const ch = after(cfg({ tl: true }));
      const notes = ch.filter(n => txt(n).includes('分层放料'));
      assert.strictEqual(notes.length, 1);
      const t = txt(notes[0]);
      assert(/左仓\s*—\s*每次到仓的第 1 轮走『第 1 次\(低位\)』列的点,其余轮走高位的原点位/.test(t), t);
      assert(t.includes('每次到仓从低位开始'), t);
      assert(/右仓\s*—\s*未启用\(每次都走高位原点位\)/.test(t), t);
      assert(ch.indexOf(notes[0]) < ch.findIndex(n => txt(n).includes('松爪')));
    });
  await run('F5b 都没勾 / 双仓停用 / B3·B5·左臂 / 旧后端: 没有标注', async () => {
    assert(!after(cfg()).some(n => txt(n).includes('分层放料')));
    assert(!after(cfg({ tl: true, bins: false })).some(n => txt(n).includes('分层放料')));
    assert(!after(cfg({ tl: true }), 'B3_transfer').some(n => txt(n).includes('分层放料')));
    assert(!after(cfg({ tl: true }), 'B5_extra').some(n => txt(n).includes('分层放料')));
    assert(!after(cfg({ tl: true }), 'A2_place', 'armleft').some(n => txt(n).includes('分层放料')));
    assert(!after(cfg({ v1: true })).some(n => txt(n).includes('分层放料')));
  });
  await run('F5c 经典流程(非裁剪)同样显示;右仓勾、左仓没勾: 文字对调', async () => {
    const notes = after(cfg({ cutter: false, tr: true })).filter(n => txt(n).includes('分层放料'));
    assert.strictEqual(notes.length, 1);
    assert(/左仓\s*—\s*未启用\(每次都走高位原点位\)/.test(txt(notes[0])) &&
           /右仓\s*—\s*每次到仓的第 1 轮走『第 1 次\(低位\)』列的点/.test(txt(notes[0])), txt(notes[0]));
  });
  await run('F5d 整页渲染: B4 块之后的下一个节点就是标注(两仓都勾)', async () => {
    const kids = render(cfg({ tl: true, tr: true })).children;
    const i = kids.findIndex(k => k.querySelectorAll('[data-op="twolevel"]').length === 2);
    assert(i >= 0 && txt(kids[i + 1]).includes('分层放料'), 'children=' + kids.length);
  });

  console.log(failed ? `\n==== ${failed} 项未通过 ====` : '\n==== ALL PASS ====');
  process.exit(failed ? 1 : 0);
})();
"""


def run_node(node: str, script: str) -> tuple[int, str]:
    r = subprocess.run([node, "-e", script], capture_output=True, text=True, timeout=120)
    return r.returncode, (r.stdout + r.stderr).rstrip()


def main() -> int:
    node = find_node()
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

    # ---- 静态检查 ----
    ver = re.findall(r'src="/static/app\.js\?v=([^"]+)"', html)
    chk("H1 index.html 的 app.js 版本号已升(浏览器不拿旧 app.js 配新页面)",
        len(ver) == 1 and ver[0] not in STALE_JS, str(ver))
    chk("H2 index.html 双仓面板灰字提到 B4 分层放料",
        "分层放料" in html and "B3 在共享段之后分仓" in html)
    api_lines = []
    for line in js.splitlines():
        m = re.match(r"\s+((?:%s)):\s+.*,$" % "|".join(API_NAMES), line)
        if m:
            api_lines.append(line)
    chk("H3 app.js API 表里 10 个方法都取得到,8 个示教/试跑方法的请求体带 low 且不再带 level",
        len(api_lines) == len(API_NAMES)
        and all("low: !!low" in l and "level" not in l for l in api_lines
                if any(n + ":" in l for n in LEVELLED)),
        f"{len(api_lines)}/{len(API_NAMES)}")
    try:
        parts = [_block(js, *BLOCK)]
        chk("H4 app.js 代码段取得出来(双仓示教 → 动作列表点击处理)",
             all(parts) and "function flTwoLevelBlock" in parts[0]
             and "function flTwoLevelNote" in parts[0], f"长度 {[len(p) for p in parts]}")
    except SystemExit as e:
        parts = []
        chk("H4 app.js 代码段取得出来", False, str(e))

    def harness(block: str) -> str:
        return (HARNESS.replace("/*__API__*/", "const API = {\n" + "\n".join(api_lines) + "\n};")
                .replace("/*__BLOCK__*/", block))

    if parts:
        rc, out = run_node(node, harness(parts[0]))
        for line in out.splitlines():
            if line.startswith(("[PASS]", "[FAIL]", "====", "!!")) or "Error" in line:
                print("  " + line)
        n_fail = sum(1 for line in out.splitlines() if line.startswith("[FAIL]"))
        chk("N node 真跑全部通过", rc == 0 and "ALL PASS" in out and not n_fail,
            f"rc={rc} 未通过 {n_fail}")
        if "ALL PASS" not in out:
            print(out[-1500:])
        # ---- 自带对照: 把层号属性改坏,对应用例必须红 ----
        bad = parts[0].replace('data-bin="${bin}" data-low="${isLow ? 1 : 0}"', 'data-bin="${bin}"')
        rc2, out2 = run_node(node, harness(bad))
        bad_fail = sum(1 for line in out2.splitlines() if line.startswith("[FAIL]"))
        chk("M 对照: 去掉按钮上的 data-low 后有用例抓到(不是空跑的绿)",
            rc2 != 0 and bad_fail >= 3, f"坏版本未通过 {bad_fail} 项")
        bad2 = parts[0].replace("if (!tl || !low) {", "if (false) {")
        rc3, out3 = run_node(node, harness(bad2))
        chk("M 对照: 旧后端也出控件时 F2 抓到",
            rc3 != 0 and "[FAIL] F2" in out3, f"rc={rc3}")
    n_fail = sum(1 for ok in FAILS if not ok)
    print(f"\n==== {len(FAILS) - n_fail}/{len(FAILS)} 通过(node: {node}; app.js={APP_JS}) ====")
    return 1 if n_fail else 0


if __name__ == "__main__":
    sys.exit(main())
