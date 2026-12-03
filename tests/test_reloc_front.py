#!/usr/bin/env python3
"""底盘页「自动重定位」前端逻辑回归:把 app.js 里的重定位段截出来,在 node 里真跑。

只编译不执行抓不到运行时错误(重定位段写在 click 回调里,语法对也可能一跑就炸)。
做法:桩掉 document/API/toast/时钟/定时器 —— Date.now 每过一个定时器走 500ms,
所以"一直不结束"的场景瞬间跑到超时;逐个出口断言结果行文字、toast、按钮复位。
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


BLOCK_MARK = "/*__RELOC_BLOCK__*/"       # HARNESS 里这个位置换成 app.js 的重定位代码段

HARNESS = r"""
// 由 tests/test_reloc_front.py 拼接执行:桩环境 + app.js 自动重定位段 + 场景
const fs = require('fs'), assert = require('assert');
const src = fs.readFileSync(process.argv[1], 'utf8');
// 「动作:」状态行的名称映射(轮询里引用,改名会静默炸掉整段刷新)
const m = src.match(/const ACTION_NAME = (\{.*?\});/);
assert(m, 'app.js 里找不到 ACTION_NAME');
eval('var ACTION_NAME = ' + m[1] + ';');
assert(ACTION_NAME.RecoverLocalization === '重定位', 'ACTION_NAME.RecoverLocalization');

// ---- 桩:时钟/定时器 ----
let __now = 0, ASYNC_TIMER = false;
const realSetTimeout = globalThis.setTimeout;
Date.now = () => __now;
globalThis.setTimeout = (fn) => {                 // 每过一个定时器时钟走 500ms
  if (ASYNC_TIMER) return realSetTimeout(fn, 0);
  __now += 500; fn(); return 0;
};

// ---- 桩:页面与后端 ----
const el = (o) => Object.assign({ textContent: '', disabled: false, value: '', l: {},
  addEventListener(ev, fn) { this.l[ev] = fn; } }, o);
let CONNECTED = true, patrolRunning = false, CONFIRM = true;
const btn = el(), line = el(), mode = el(), to = el();
const $chStatus = { classList: { contains: () => CONNECTED } };
const document = { getElementById: (id) =>
  ({ btnChRelocalize: btn, chRelocLine: line, chRelocMode: mode, chRelocTimeout: to })[id] };
const toasts = [], confirms = [], calls = { reloc: [], loc: 0, get: 0 };
const toast = (msg, type) => toasts.push([msg, type]);
const confirm = (msg) => { confirms.push(msg); return CONFIRM; };
let SCRIPT = [], AFTER = null, RELOC_ERR = '', LOC_ERR = '', BEFORE = null;
const API = {
  chRelocalize: async (rotate, timeout_s) => {
    calls.reloc.push([rotate, timeout_s]);
    if (RELOC_ERR) throw new Error(RELOC_ERR);
    return { ok: true, action_id: 42, rotate, timeout_s, pose_before: BEFORE.pose, quality_before: BEFORE.quality };
  },
  chActionGet: async () => {
    const s = SCRIPT[calls.get++];
    if (s instanceof Error) throw s;
    return { action: s };
  },
  chLocStatus: async () => { calls.loc++; if (LOC_ERR) throw new Error(LOC_ERR); return AFTER; },
};
const snap = (x, y, yaw, quality) => ({ pose: { x, y, yaw }, quality });

// ======================= app.js 里的自动重定位段(原样) =======================
/*__RELOC_BLOCK__*/
// ===========================================================================

const click = () => btn.l.click();
let failed = 0;
async function run(name, o, verify) {
  Object.assign(calls, { loc: 0, get: 0 });
  toasts.length = confirms.length = calls.reloc.length = 0;
  __now = 0; ASYNC_TIMER = !!o.asyncTimer;
  SCRIPT = o.script || []; AFTER = o.after || null;
  RELOC_ERR = o.relocErr || ''; LOC_ERR = o.locErr || '';
  BEFORE = o.before || snap(1, 2, 0.5, 67);
  mode.value = o.mode || 'rotate'; to.value = String(o.timeout ?? 30);
  CONNECTED = o.connected ?? true; patrolRunning = !!o.patrol; CONFIRM = o.confirm ?? true;
  line.textContent = ''; btn.textContent = '🔄 自动重定位';
  if (!o.noClick) await click();
  try { verify(); console.log('[PASS] ' + name); }
  catch (e) { failed++; console.log('[FAIL] ' + name + '  → ' + String(e.message).split('\n')[0]
            + (line.textContent ? '\n        结果行: ' + line.textContent : '')); }
}
const running = (stage) => ({ action_id: 42, action_name: 'slamtec.agent.actions.RecoverLocalizationAction',
                              stage: stage || 'ROTATING', state: { status: 1 } });
const done = (result, reason) => ({ action_id: 42, state: { status: 4, result, reason: reason || '' } });
const last = () => toasts[toasts.length - 1] || [];

(async () => {
  await run('F1 成功:下发(旋转,30s) → 轮询到结束 → 成功行 + 质量前后 + 位置修正',
    { script: [running(), running(), done(0)], after: snap(1.03, 2, 0.6, 92) },
    () => {
      assert.deepStrictEqual(calls.reloc, [[true, 30]]);
      assert.deepStrictEqual(last(), ['重定位成功', 'success']);
      assert(line.textContent.startsWith('✅ 重定位成功 · 用时 '), line.textContent);
      assert(line.textContent.includes('定位质量 67→92(0~100)'), line.textContent);
      assert(line.textContent.includes('位置修正 3.0cm / 5.7°'), line.textContent);
      assert(confirms[0].includes('超时 30s') && confirms[0].includes('原地旋转扫描'), confirms[0]);
      assert.strictEqual(btn.disabled, false); assert.strictEqual(btn.textContent, '🔄 自动重定位');
      assert.strictEqual(calls.loc, 1);
    });

  await run('F2 轮询途中接口报错:跳过那一拍,照样拿到结果',
    { script: [new Error('HTTP 502'), running(), new Error('boom'), done(0)], after: snap(1, 2, 0.5, 70) },
    () => { assert(line.textContent.startsWith('✅ 重定位成功'), line.textContent); assert.strictEqual(calls.get, 4); });

  await run('F3 失败:result=-1 带原因',
    { script: [running(), done(-1, 'TIMEOUT')], after: snap(1, 2, 0.5, 67) },
    () => {
      assert(line.textContent.startsWith('❌ 重定位失败(TIMEOUT) · 用时 '), line.textContent);
      assert.deepStrictEqual(last(), ['重定位失败(TIMEOUT)', 'error']);
      assert.strictEqual(btn.disabled, false);
    });

  await run('F4 被取消(⏹ 或被新动作顶掉):result=-2',
    { script: [running(), done(-2, 'aborted')], after: snap(1, 2, 0.5, 67) },
    () => {
      assert(line.textContent.startsWith('⏹ 重定位已取消'), line.textContent);
      assert.deepStrictEqual(last(), ['重定位已取消', 'info']);
    });

  await run('F5 底盘查不到该动作:结果未知',
    { script: [null], after: snap(1, 2, 0.5, 67) },
    () => {
      assert(line.textContent.includes('⚠ 重定位结果未知:底盘已查不到该动作'), line.textContent);
      assert.deepStrictEqual(last(), ['重定位结果未知', 'info']);
    });

  await run('F6 一直不结束:到 超时+15s 放手,按钮复位,忙标志释放',
    { script: Array(400).fill(running()), timeout: 10, after: snap(1, 2, 0.5, 67) },
    () => {
      assert(line.textContent.includes('超时 25s 动作仍未结束'), line.textContent + ` get=${calls.get}`);
      assert.strictEqual(btn.disabled, false); assert.strictEqual(btn.textContent, '🔄 自动重定位');
    });

  await run('F7 静止重定位 + 超时钳位(填 3 → 5s)',
    { mode: 'still', timeout: 3, script: [done(0)], after: snap(1, 2, 0.5, 80) },
    () => {
      assert.deepStrictEqual(calls.reloc, [[false, 5]]);
      assert(confirms[0].includes('原地不动') && confirms[0].includes('超时 5s'), confirms[0]);
    });
  await run('F7 超时钳位(填 500 → 120s)',
    { timeout: 500, script: [done(0)], after: snap(1, 2, 0.5, 80) },
    () => assert.deepStrictEqual(calls.reloc, [[true, 120]]));

  await run('F8 巡逻运行中:拒绝,不发请求',
    { patrol: true, script: [done(0)] },
    () => { assert.deepStrictEqual(calls.reloc, []); assert.deepStrictEqual(last(), ['巡逻运行中,请先停止巡逻再重定位', 'error']); });

  await run('F9 底盘未连接:拒绝,不发请求',
    { connected: false, script: [done(0)] },
    () => { assert.deepStrictEqual(calls.reloc, []); assert.deepStrictEqual(last(), ['底盘未连接', 'error']); });

  const guardMsg = '底盘流水线协作进行中(双臂可能未收回),禁止手动移动底盘;需要先 ■终止协作';
  await run('F10 后端拒绝(协作进行中 409):结果行显示原因,不进轮询',
    { relocErr: guardMsg, script: [done(0)] },
    () => {
      assert.deepStrictEqual(calls.reloc, [[true, 30]]); assert.strictEqual(calls.get, 0);
      assert(line.textContent === '❌ 下发失败: ' + guardMsg, line.textContent);
      assert.deepStrictEqual(last(), ['自动重定位失败: ' + guardMsg, 'error']);
      assert.strictEqual(btn.disabled, false);
    });

  await run('F11 用户点"取消"确认框:什么都不发',
    { confirm: false, script: [done(0)] },
    () => { assert.deepStrictEqual(calls.reloc, []); assert.strictEqual(line.textContent, ''); });

  await run('F12 动作状态是字符串/扁平结构(固件口径兼容)',
    { script: [{ action_id: 7, status: 'running' }, { action_id: 7, status: 'done', result: 'success' }],
      after: snap(1, 2, 0.5, 70) },
    () => assert(line.textContent.startsWith('✅ 重定位成功'), line.textContent));
  await run('F12 result 是英文 aborted',
    { script: [{ state: { status: 'Done', result: 'aborted' } }], after: snap(1, 2, 0.5, 67) },
    () => assert(line.textContent.startsWith('⏹ 重定位已取消'), line.textContent));
  await run('F12 result 缺省 + 失败串',
    { script: [{ state: { status: 4 } }], after: snap(1, 2, 0.5, 67) },
    () => assert(line.textContent.startsWith('✅ 重定位成功'), line.textContent));
  await run('F12 result=-1 原因缺省',
    { script: [done(-1)], after: snap(1, 2, 0.5, 67) },
    () => assert(line.textContent.startsWith('❌ 重定位失败 · 用时 '), line.textContent));

  await run('F13 老固件没有定位质量接口:前"?";后拍失败则不显示对比',
    { before: snap(1, 2, 0.5, null), script: [done(0)], after: snap(1, 2, 0.5, 80) },
    () => assert(line.textContent.includes('定位质量 ?→80(0~100)'), line.textContent));
  await run('F13 结束后读定位状态失败:仍报成功,质量显示"→?",没有位置修正',
    { locErr: 'HTTP 502', script: [done(0)] },
    () => {
      assert(line.textContent.startsWith('✅ 重定位成功'), line.textContent);
      assert(line.textContent.includes('定位质量 67→?(0~100)'), line.textContent);
      assert(!line.textContent.includes('位置修正'), line.textContent);
    });

  // 3.1rad=177.6°, -3.1rad=-177.6°:两朝向实际只差 4.8°;直接相减会得 355.2°
  await run('F14 朝向差按 ±180° 取最短(3.1 → -3.1 rad = 4.8°,不是 355.2°)',
    { before: snap(1, 2, 3.1, 67), script: [done(0)], after: snap(1, 2, -3.1, 67) },
    () => assert(line.textContent.includes('位置修正 0.0cm / 4.8°'), line.textContent));

  await run('F15 进行中连点:第二击被挡、只下发一次;结束后按钮/忙标志复位,再点能正常下发',
    { noClick: true, asyncTimer: true, after: snap(1, 2, 0.5, 67),
      script: [running('ROTATING'), running(), running(), running(), done(0)] },
    async () => {
      const tick = () => new Promise(r => realSetTimeout(r, 5));
      const p1 = click();                      // 第一击:真异步定时器,让它跑在半路
      await tick(); await tick();
      assert.strictEqual(btn.disabled, true, '运行中按钮应禁用');
      assert.strictEqual(btn.textContent, '⏳ 重定位中…', btn.textContent);
      assert(line.textContent.includes('⏳ 重定位进行中') && line.textContent.includes('ROTATING'),
             line.textContent);
      assert.strictEqual(calls.reloc.length, 1, JSON.stringify(calls.reloc));
      await click();                           // 第二击:应被挡
      assert.deepStrictEqual(last(), ['重定位进行中,要停请点 ⏹ 取消动作', 'info']);
      assert.strictEqual(calls.reloc.length, 1, '第二击不该再下发: ' + JSON.stringify(calls.reloc));
      await p1;
      assert(line.textContent.startsWith('✅ 重定位成功'), line.textContent);
      assert.strictEqual(btn.disabled, false); assert.strictEqual(btn.textContent, '🔄 自动重定位');
      await click();                           // 忙标志已释放:再点=重新下发
      assert.strictEqual(calls.reloc.length, 2, JSON.stringify(calls.reloc));
      assert.deepStrictEqual(calls.reloc, [[true, 30], [true, 30]]);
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
    # 桩 DOM 测不出"页面上没有这个元素":代码段引用的 id 必须都在 index.html 里
    html = INDEX_HTML.read_text(encoding="utf-8")
    missing = sorted({i for i in re.findall(r"getElementById\('([^']+)'\)", _block(src))
                      if not re.search(r'id="' + re.escape(i) + r'"', html)})
    if missing:
        print(f"[FAIL] 页面缺少元素: {missing}(index.html 与 app.js 不同步,点击即报错)")
        return 1
    print(f"[PASS] 重定位段引用的页面元素都在 index.html 里")
    proc = subprocess.run([node, "-e", HARNESS.replace(BLOCK_MARK, _block(src)), str(APP_JS)],
                          capture_output=True, text=True, timeout=120)
    sys.stdout.write(proc.stdout)
    if proc.returncode and not proc.stdout.strip():
        sys.stdout.write(proc.stderr[-2000:])
    return proc.returncode


def _block(src: str) -> str:
    begin, end = "// ---- 自动重定位(RecoverLocalizationAction)", \
                 "document.getElementById('btnChMapSave').addEventListener"
    i0, i1 = src.find(begin), src.find(end, src.find(begin))
    if i0 < 0 or i1 < i0:
        raise SystemExit(f"app.js 里找不到自动重定位代码段标记: {begin!r}")
    return src[i0:i1]


if __name__ == "__main__":
    sys.exit(main())
