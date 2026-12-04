#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""物料检测页「整箱标号表 + 人工干预横幅」前端逻辑回归:把 app.js 里的
pkRenderRows 与人工干预信号段原样截出来,在 node 里真跑(只编译不执行抓不到
click 回调里的运行时错误)。

覆盖: 顺位 1 高亮/标号 L层-位/确认文案;横幅 无信号→隐藏、有信号→显示且
只 toast 一次;「已处理」带 signal_id;webhook 读/存/测试信号。
自带对照: 把 ack 改成不带 signal_id 的坏版本必须被 F4 抓到。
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
    tag, textContent: '', value: '', className: '', _html: '',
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
for (const id of ['ivBanner', 'ivMsg', 'ivSub', 'ivAck', 'ivResume', 'ivWebhook',
                  'ivHookSave', 'ivHookTest', 'pkBagTable']) els[id] = mkEl(id);
els.ivBanner.style.display = 'none';
els.ivResume.style.display = 'none';
const tbody = mkEl('tbody');
const document = {
  activeElement: null,
  getElementById: (id) => els[id],
  querySelector: (sel) => sel === '#pkBagTable tbody' ? tbody : null,
  createElement: (tag) => mkEl(tag),
};
const toasts = [], starts = [], acks = [], hooks = [], resumes = [];
let ivState = { active: false, signal: null, flow_hold: null, webhook_url: 'http://127.0.0.1:9/h' };
let testCalls = 0, confirmMsg = '', confirmAns = true;
const toast = (m, t) => toasts.push([m, t]);
const confirm = (m) => { confirmMsg = m; return confirmAns; };
const pkStart = (n, d) => starts.push([n, d]);
const setInterval = () => 1;
const API = {
  ivGet: async () => ivState,
  ivAck: async (b) => {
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
};

/*__RENDER_BLOCK__*/
/*__IV_BLOCK__*/

const SIG = {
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
let failed = 0;
async function run(name, fn) {
  toasts.length = starts.length = acks.length = hooks.length = resumes.length = 0;
  testCalls = 0; confirmMsg = ''; confirmAns = true; ivShownId = 0; ivHold = null;
  els.ivBanner.style.display = 'none'; els.ivResume.style.display = 'none';
  els.ivAck.style.display = ''; els.ivMsg.textContent = els.ivSub.textContent = '';
  try { await fn(); console.log('[PASS] ' + name); }
  catch (e) { failed++; console.log('[FAIL] ' + name + '  → ' + String(e.message).split('\n')[0]); }
}

(async () => {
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
  await run('F3 横幅: 无信号隐藏;有信号显示文案+副行(袋/层位/来源/原因);同号不重复 toast', async () => {
    await ivPoll();
    assert.strictEqual(els.ivBanner.style.display, 'none');
    ivState = SIG;
    await ivPoll();
    assert.strictEqual(els.ivBanner.style.display, '');
    assert(els.ivMsg.textContent.includes('L1-9'), els.ivMsg.textContent);
    const sub = els.ivSub.textContent;
    assert(sub.includes('袋 L1-9(第1层第9位)') && sub.includes('来源:流水线') &&
           sub.includes('原因:IK failed') && sub.includes('信号#3'), sub);
    assert.strictEqual(toasts.length, 1);
    await ivPoll();
    assert.strictEqual(toasts.length, 1, '同一条信号不应重复 toast');
    ivState = { ...SIG, signal: { ...SIG.signal, id: 4 } };
    await ivPoll();
    assert.strictEqual(toasts.length, 2, '新信号要再 toast');
  });
  await run('F4 已处理: 带上当前信号 id;清掉后横幅隐藏', async () => {
    ivState = SIG;
    await ivPoll();
    await els.ivAck.l.click();
    assert.deepStrictEqual(acks, [{ signal_id: 3 }]);
    await ivPoll();
    assert.strictEqual(els.ivBanner.style.display, 'none');
    assert(toasts.some(t => t[0] === '已标记为处理完成'), JSON.stringify(toasts));
  });
  await run('F5 轮询/接口出错不打扰: 横幅状态保持,不抛未处理异常', async () => {
    const get = API.ivGet, ack = API.ivAck;
    API.ivGet = async () => { throw new Error('HTTP 502'); };
    await ivPoll();                                   // 不应抛
    API.ivGet = get;
    API.ivAck = async () => { throw new Error('boom'); };
    await els.ivAck.l.click();                        // 只 toast
    assert(toasts.some(t => t[0].startsWith('清除失败: boom')), JSON.stringify(toasts));
    API.ivAck = ack;
  });
  await run('F6 webhook: 读回/保存(去空格)/测试信号', async () => {
    await ivHookRefresh();
    assert.strictEqual(els.ivWebhook.value, 'http://127.0.0.1:9/h');
    els.ivWebhook.value = '  http://127.0.0.1:99/cb ';
    await els.ivHookSave.l.click();
    assert.deepStrictEqual(hooks, ['http://127.0.0.1:99/cb']);
    await els.ivHookTest.l.click();
    assert.strictEqual(testCalls, 1);
    await ivPoll();
    assert.strictEqual(els.ivBanner.style.display, '', '测试信号也要弹横幅');
    assert(els.ivSub.textContent.includes('来源:手动测试'), els.ivSub.textContent);
  });
  await run('F7 流水线挂起: 显「继续」隐「已处理」;取消确认不动;确认带 signal_id 放行', async () => {
    const HOLD = { arm: 'armleft', signal_id: 3, label: 'L1-9', waited_s: 4.2 };
    ivState = { ...SIG, flow_hold: HOLD };
    await ivPoll();
    assert.strictEqual(els.ivBanner.style.display, '');
    assert.strictEqual(els.ivResume.style.display, '', '挂起时要显示继续按钮');
    assert.strictEqual(els.ivAck.style.display, 'none', '挂起时隐藏已处理按钮(防误消警却仍挂着)');
    assert(els.ivSub.textContent.includes('已暂停 4.2s'), els.ivSub.textContent);
    confirmAns = false;
    await els.ivResume.l.click();
    assert.strictEqual(resumes.length, 0, '取消确认不放行');
    assert(confirmMsg.includes('L1-9') && confirmMsg.includes('手已离开'), confirmMsg);
    confirmAns = true;
    await els.ivResume.l.click();
    assert.deepStrictEqual(resumes, [{ signal_id: 3 }]);
    assert(toasts.some(t => t[0].includes('已继续') && t[0].includes('L1-9')), JSON.stringify(toasts));
    await ivPoll();
    assert.strictEqual(els.ivBanner.style.display, 'none');
  });
  await run('F8 挂起但信号已被外部消警: 横幅仍出现并给「继续」,不锁死流水线', async () => {
    ivState = { active: false, signal: null, webhook_url: '',
                flow_hold: { arm: 'armleft', signal_id: 8, label: 'L2-3', waited_s: 9 } };
    await ivPoll();
    assert.strictEqual(els.ivBanner.style.display, '');
    assert.strictEqual(els.ivResume.style.display, '');
    assert.strictEqual(els.ivAck.style.display, 'none');
    assert(els.ivMsg.textContent.includes('L2-3'), els.ivMsg.textContent);
  });
  if (failed) process.exit(1);
})().catch(e => { console.error(e); process.exit(2); });
"""


def run_node(node, src, render_block, iv_block):
    harness = (src.replace("/*__RENDER_BLOCK__*/", render_block)
                  .replace("/*__IV_BLOCK__*/", iv_block))
    return subprocess.run([node, "-e", harness], capture_output=True, text=True)


def main():
    node = find_node()
    if not node:
        print("SKIP: 找不到 node(VS Code/Cursor 远程 server 自带的那个)")
        return 0
    js = APP_JS.read_text(encoding="utf-8")
    html = INDEX_HTML.read_text(encoding="utf-8")

    missing = [i for i in ("ivBanner", "ivMsg", "ivSub", "ivAck", "ivResume",
                           "ivWebhook", "ivHookSave", "ivHookTest",
                           "pkPerLayer", "pkLayerMm", "pkBagTable")
               if f'id="{i}"' not in html]
    print(("[PASS] index.html 新增元素 id 齐全" if not missing
           else f"[FAIL] index.html 缺 id: {missing}"))

    s1 = js.index("function pkRenderRows(rows) {")
    e1 = js.index("document.getElementById('pkScan')", s1)
    s2 = js.index("// ===== 人工干预信号(全局横幅) =====")
    e2 = js.index("ivHookRefresh();", s2) + len("ivHookRefresh();")
    render, iv = js[s1:e1], js[s2:e2]

    r = run_node(node, HARNESS, render, iv)
    print(r.stdout.rstrip())
    if r.returncode not in (0, 1):
        print(r.stderr.rstrip())
    ok = r.returncode == 0 and not missing

    # 自检: ack 不带 signal_id 的坏版本必须被 F4 抓到(证明用例真的在管事)
    bad = iv.replace("API.ivAck(ivShownId ? { signal_id: ivShownId } : {})",
                     "API.ivAck({})")
    assert bad != iv, "自检替换没生效(app.js 里 ack 调用写法变了)"
    r2 = run_node(node, HARNESS, render, bad)
    caught = r2.returncode == 1 and "[FAIL] F4" in r2.stdout
    print(("[PASS] 自检1: 去掉 ack signal_id 的坏版本被 F4 抓到" if caught
           else f"[FAIL] 自检1: 坏版本没被抓到 rc={r2.returncode}\n{r2.stdout}{r2.stderr}"))
    bad2 = iv.replace("API.flManualResume(ivShownId ? { signal_id: ivShownId } : {})",
                      "API.flManualResume({})")
    assert bad2 != iv, "自检2替换没生效"
    r3 = run_node(node, HARNESS, render, bad2)
    caught2 = r3.returncode == 1 and "[FAIL] F7" in r3.stdout
    print(("[PASS] 自检2: 去掉 resume signal_id 的坏版本被 F7 抓到" if caught2
           else f"[FAIL] 自检2: 坏版本没被抓到 rc={r3.returncode}\n{r3.stdout}{r3.stderr}"))
    print("\n" + ("ALL PASS" if ok and caught and caught2 else "FAILED"))
    return 0 if (ok and caught and caught2) else 1


if __name__ == "__main__":
    sys.exit(main())
