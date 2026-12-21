#!/usr/bin/env python3
"""颠倒袋转正(arms.armleft.upright_fix,2026-12-07)前端逻辑回归:把 app.js 里相关的
代码段截出来,在 node 里用桩页面真跑(语法编译抓不到回调里的一跑就炸)。

覆盖: 左臂卡复选框回填 + 灰字现算(flUprightRender)、动作列表里的只读标注
(flUprightNote / flAppendAfter)、复选框 change 处理器、物料检测页扫描表的
"⚠ 颠倒"小标(pkRenderRows),以及 index.html 里新元素/版本号齐全。
node 本机没有全局安装,用 VS Code / Cursor 远程 server 自带的那个。
运行: python3 tests/test_upright_front.py
"""
import glob
import os
import re
import shutil
import subprocess
import sys
from pathlib import Path

WEB = Path(__file__).resolve().parents[1]
APP_JS = WEB / "static" / "app.js"
INDEX_HTML = APP_JS.with_name("index.html")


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


STEPS_BLOCK = ("// ---- 动作列表里的自动步骤标注(只显示,不参与任何控制)",
               "function flRenderActions(arm, containerId, r) {")
STEPS_CONST = ("const FL_PICK_STEPS_CUT = [", "];\n")
PK_BLOCK = ("function pkRenderRows(rows) {",
            "document.getElementById('pkScan').addEventListener")
TOGGLE_BLOCK = ("// 左臂颠倒袋自动转正(只影响下一次启动的流水线;立即保存)",
                "document.getElementById('flSaveMkL').addEventListener")

HARNESS = r"""
// 由 tests/test_upright_front.py 拼接执行: 桩页面 + app.js 的相关代码段 + 场景
const assert = require('assert');

// ---- 桩:页面 ----
const REG = {};
function mkEl(id, tag) {
  const el = { id, tag, children: [], textContent: '', disabled: false, checked: false,
               className: '', style: {}, _l: {}, _html: '' };
  el.appendChild = c => { el.children.push(c); return c; };
  Object.defineProperty(el, 'innerHTML', { get() { return el._html; }, set(v) { el._html = v; } });
  el.addEventListener = (ev, fn) => { el._l[ev] = fn; };
  el.querySelector = () => el._q || (el._q = mkEl('inner', 'button'));
  REG[id] = el;
  return el;
}
const TB = mkEl('pkTbody', 'tbody'), PKTABLE = mkEl('pkBagTable', 'table');
// 左臂卡的两个新元素: 复选框要先在(复选框处理器一加载就注册监听),灰字每次场景重置
mkEl('flUprightL', 'input'); mkEl('flUprightInfo', 'span');
const document = {
  getElementById: (id) => REG[id] || null,
  querySelector: (sel) => (sel === '#pkBagTable tbody' ? TB : null),
  createElement: (tag) => mkEl('tmp', tag),
};
const toasts = [], posts = [];
const toast = (msg, type) => toasts.push([msg, type]);
let POST_ERR = '', refreshed = 0;
const API = { flConfigSet: async (body) => {
  if (POST_ERR) throw new Error(POST_ERR);
  posts.push(JSON.parse(JSON.stringify(body))); return { ok: true }; } };
const flRefresh = async () => { refreshed++; };

@@CONST@@
@@STEPS@@
@@PK@@
@@TOGGLE@@

// ============================ 场景 ============================
let failed = 0;
async function run(name, verify) {
  toasts.length = posts.length = 0; POST_ERR = ''; refreshed = 0;
  try { await verify(); console.log('[PASS] ' + name); }
  catch (e) { failed++; console.log('[FAIL] ' + name + '  → ' + String(e.message).split('\n')[0]); }
}
// 流水线3 左臂的真实示教 J7(2026-12-07)
const J7 = [77.7, 70.8];
const wp = j7 => ({ joints_deg: [-78.7, -55.2, -94.3, 92.8, 34.7, 77.6, j7],
                    end_pose: { position: [-0.328, 0.09, 0.418], orientation: [0, 0, 0, 1] } });
const cfgL = (o = {}) => ({
  cutter: { enabled: o.cutter !== false, middle_revs: 10 },
  gate: { mode: 'startup' },
  arms: {
    armleft: { skip_pick: !!o.skip,
               upright_fix: { enabled: !!o.enabled, j7_deg: o.j7 ?? -180 },
               actions: { A1_transfer: { waypoints: [wp(106.4)] },
                          A2_place: { waypoints: o.a2 || [wp(J7[0]), wp(J7[1])] } } },
    armright: { actions: { B0_pre: { waypoints: [] }, B1_approach: { waypoints: [] },
                           B2_pick: { waypoints: [] }, B3_transfer: { waypoints: [] },
                           B4_place: { waypoints: [] }, B5_extra: { waypoints: [] } },
                align: {}, post_grippers: {} },
  },
});
const mkInfo = () => { REG.flUprightInfo = mkEl('flUprightInfo', 'span'); REG.flUprightL.checked = false; };

(async () => {
  // ---- F1 左臂卡: 复选框回填 + 灰字现算 ----
  await run('F1a 开关开 + 真实 A2 示教: 勾上;灰字写出 点1/点2 的 J7 与转正后的点2', async () => {
    mkInfo();
    flUprightRender(cfgL({ enabled: true }));
    assert.strictEqual(REG.flUprightL.checked, true);
    const t = REG.flUprightInfo.textContent;
    assert(t.includes('点1 J7 77.7° → 点2 J7 70.8°'), t);
    assert(t.includes('转 -180°,点2 变 -109.2°'), t);
    assert(t.includes('回 A1'), t);
  });
  await run('F1b 开关关: 不勾,灰字照算(让人看到勾上会怎么转)', async () => {
    mkInfo();
    flUprightRender(cfgL({ enabled: false }));
    assert.strictEqual(REG.flUprightL.checked, false);
    assert(REG.flUprightInfo.textContent.includes('点2 变 -109.2°'));
  });
  await run('F1c A2 只有 1 个路点 / 读不到 J7 / 自定义转角: 灰字分别说清', async () => {
    mkInfo();
    flUprightRender(cfgL({ a2: [wp(J7[0])] }));
    assert(REG.flUprightInfo.textContent.includes('1 个路点') &&
           REG.flUprightInfo.textContent.includes('无处可转'));
    const w6 = wp(70.8); w6.joints_deg = [1, 2, 3, 4, 5, 6];
    flUprightRender(cfgL({ a2: [wp(J7[0]), w6] }));
    assert(REG.flUprightInfo.textContent.includes('读不到 J7'));
    flUprightRender(cfgL({ j7: 90 }));
    assert(REG.flUprightInfo.textContent.includes('转 +90°,点2 变 160.8°'), REG.flUprightInfo.textContent);
  });
  await run('F1d 页面上没有这个复选框/灰字(旧页面混跑): 不抛错', async () => {
    const keepL = REG.flUprightL, keepI = REG.flUprightInfo;
    delete REG.flUprightL; delete REG.flUprightInfo;
    try {
      flUprightRender(cfgL({ enabled: true }));
      REG.flUprightL = keepL; delete REG.flUprightInfo;
      flUprightRender(cfgL({ enabled: true }));
      assert.strictEqual(REG.flUprightL.checked, true, '缺灰字不影响复选框回填');
    } finally { REG.flUprightL = keepL; REG.flUprightInfo = keepI; }
  });

  // ---- F2 动作列表里的只读标注 ----
  const after = (arm, name, r) => { const el = mkEl('c', 'div'); flAppendAfter(el, arm, name, r, {}); return el.children; };
  await run('F2a 裁剪方案·开关开: A2 卡后第一行就是转正标注,排在"等推杆"之前', async () => {
    const ch = after('armleft', 'A2_place', { config: cfgL({ enabled: true }) });
    assert(ch.length >= 3, 'children=' + ch.length);
    assert(ch[0].textContent.includes('颠倒袋转正'), ch[0].textContent);
    assert(ch[0].textContent.includes('A2 点1→点2 这一段里只转 J7 -180°'), ch[0].textContent);
    assert(ch[1]._html.includes('等推杆让位'), '转正标注应排在等推杆之前');
  });
  await run('F2b 开关关: 没有转正标注(页面不多说)', async () => {
    const ch = after('armleft', 'A2_place', { config: cfgL({ enabled: false }) });
    assert(!ch.some(n => (n.textContent || '').includes('颠倒袋转正')));
  });
  await run('F2c 开关开但『跳过视觉吸取』/ A2 不足 2 点: 标注点明不会转', async () => {
    let ch = after('armleft', 'A2_place', { config: cfgL({ enabled: true, skip: true }) });
    assert(ch[0].textContent.includes('『跳过视觉吸取』也勾着') &&
           ch[0].textContent.includes('不会转'), ch[0].textContent);
    ch = after('armleft', 'A2_place', { config: cfgL({ enabled: true, a2: [wp(J7[0])] }) });
    assert(ch[0].textContent.includes('只有 1 个路点') && ch[0].textContent.includes('不会转'), ch[0].textContent);
  });
  await run('F2d A1 卡后、右臂各卡后: 都不插转正标注(转正只属于 A2)', async () => {
    for (const [arm, name] of [['armleft', 'A1_transfer'], ['armright', 'B0_pre'],
                               ['armright', 'B2_pick'], ['armright', 'B4_place']]) {
      const ch = after(arm, name, { config: cfgL({ enabled: true }) });
      assert(!ch.some(n => (n.textContent || '').includes('颠倒袋转正')), arm + '/' + name);
    }
  });
  await run('F2e 经典流程(非裁剪)·开关开: A2 卡后标明"不生效"(后端同样不转)', async () => {
    const ch = after('armleft', 'A2_place', { config: cfgL({ enabled: true, cutter: false }) });
    assert(ch[0].textContent.includes('颠倒袋转正') && ch[0].textContent.includes('不生效') &&
           ch[0].textContent.includes('未启用裁剪编排'), ch[0].textContent);
    assert(!ch[0].textContent.includes('只转 J7'), '不生效时不要写成会转');
    assert(ch[1].textContent.includes('置 FILLED'));
  });
  await run('F1e 非裁剪方案: 灰字开头说明不生效(开关开/关两种措辞),后面照算 J7', async () => {
    mkInfo();
    flUprightRender(cfgL({ enabled: true, cutter: false }));
    assert(REG.flUprightInfo.textContent.startsWith('本方案未启用裁剪编排 —— 转正不生效'),
           REG.flUprightInfo.textContent);
    assert(REG.flUprightInfo.textContent.endsWith('点2 变 -109.2°;放完回 A1 的关节回放把 J7 转回示教值'));
    flUprightRender(cfgL({ enabled: false, cutter: false }));
    assert(REG.flUprightInfo.textContent.startsWith('转正只在裁剪方案(流水线3)生效'));
  });

  // ---- F3 物料检测页扫描表: "⚠ 颠倒"小标(与后端同一口径 ≥90°) ----
  await run('F3a 颠倒袋(-178.5°)标出、正立袋(+1.2°)不标;与可达状态并排', async () => {
    const rows = [{ order: 1, layer: 1, slot: 4, label: 'L1-4', cls: 'back', conf: 0.91, z_mm: 530,
                    p_base: [0.1, 0.2, 0.3], reachable: true, head_dev_deg: -178.5 },
                   { order: 2, layer: 1, slot: 7, label: 'L1-7', cls: 'back', conf: 0.90, z_mm: 531,
                    p_base: [0.1, 0.2, 0.4], reachable: false, precheck_note: 'x', head_dev_deg: 1.2 },
                   { order: 3, layer: 1, slot: 9, cls: 'front', conf: 0.9, z_mm: 531,
                    p_base: [0.1, 0.2, 0.5], head_dev_deg: null }];
    pkRenderRows(rows);
    const html = TB.children.map(tr => tr.innerHTML);
    assert.strictEqual(html.length, 3);
    assert(html[0].includes('⚠ 颠倒') && html[0].includes('-178.5°'), html[0]);
    assert(html[0].includes('pk-state">✓ <span'), '可达状态仍在,颠倒小标紧跟其后: ' + html[0]);
    assert(!html[1].includes('⚠ 颠倒') && html[1].includes('预检不可达'), html[1]);
    assert(!html[2].includes('⚠ 颠倒'), '朝向未知不标');
  });

  // ---- F4 复选框 change: 立即保存、只翻 enabled;失败回滚 ----
  await run('F4a 勾上 → POST {armleft:{upright_fix:{enabled:true}}} + 提示 + 刷新', async () => {
    mkInfo();
    const el = REG.flUprightL;
    el.checked = true;
    await el._l.change({ target: el });
    assert.deepStrictEqual(posts, [{ armleft: { upright_fix: { enabled: true } } }]);
    assert(toasts[0][0].includes('已启用') && toasts[0][0].includes('低速'), toasts[0][0]);
    assert.strictEqual(refreshed, 1);
  });
  await run('F4b 取消 → enabled:false', async () => {
    mkInfo();
    const el = REG.flUprightL;
    el.checked = false;
    await el._l.change({ target: el });
    assert.deepStrictEqual(posts, [{ armleft: { upright_fix: { enabled: false } } }]);
    assert(toasts[0][0].includes('已关闭'));
  });
  await run('F4c 保存失败: 复选框弹回原状 + 红色提示,不刷新', async () => {
    mkInfo();
    const el = REG.flUprightL;
    POST_ERR = '流水线运行中';
    el.checked = true;
    await el._l.change({ target: el });
    assert.strictEqual(el.checked, false);
    assert.deepStrictEqual(toasts, [['流水线运行中', 'error']]);
    assert.strictEqual(refreshed, 0);
  });

  console.log(failed ? `\n==== ${failed} 项未通过 ====` : '\n==== ALL PASS ====');
  process.exit(failed ? 1 : 0);
})();
"""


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

    # ---- 静态: index.html 的新元素、版本号;新代码引用的 id 页面里都有 ----
    ids = re.findall(r'id="(flUpright[A-Za-z]*)"', html)
    chk("H1 index.html 有复选框 flUprightL 与灰字 flUprightInfo",
        sorted(ids) == ["flUprightInfo", "flUprightL"], str(ids))
    ver = re.findall(r'src="/static/app\.js\?v=([^"]+)"', html)
    # 版本号不钉死具体名字(别的功能会提版本号,钉死就红): 只要求不早于本功能上线那天
    chk("H2 app.js 版本号已升(浏览器不会拿旧 app.js 配新页面)",
        len(ver) == 1 and ver[0][:8].isdigit() and ver[0][:8] >= "20261207", str(ver))
    used = set(re.findall(r"getElementById\('(flUpright[A-Za-z]*)'\)", js))
    chk("H3 新代码用到的 id 页面里都存在", used <= set(ids), f"用到 {sorted(used)}")
    label = _block(html, 'id="flUprightL"', "</label>")
    n_quote = label.count('"')
    chk("H4 复选框所在行的 title 属性引号成对(内层用『』,不会截断属性)",
        n_quote == 2 and "颠倒袋自动转正" in label, f"引号数 {n_quote}")
    # 三个代码段都取得出来(改名/挪位时这里先报,比线上静默失效强)
    try:
        parts = [_block(js, *STEPS_BLOCK), _block(js, *STEPS_CONST),
                 _block(js, *PK_BLOCK), _block(js, *TOGGLE_BLOCK)]
        chk("H5 app.js 四个代码段都取得出来(标注块/步骤常量/扫描表/复选框处理器)",
            all(parts) and "function flUprightRender" in parts[0]
            and "function flUprightNote" in parts[0], f"长度 {[len(p) for p in parts]}")
    except SystemExit as e:
        parts = []
        chk("H5 app.js 四个代码段都取得出来", False, str(e))
    if len(parts) == 4:
        # _block 取 [begin, end) 不含结束标记: 常量数组的收尾 "];" 要补回去
        script = (HARNESS.replace("@@CONST@@", parts[1] + STEPS_CONST[1])
                  .replace("@@STEPS@@", parts[0])
                  .replace("@@PK@@", parts[2]).replace("@@TOGGLE@@", parts[3]))
        r = subprocess.run([node, "-e", script], capture_output=True, text=True, timeout=120)
        out = (r.stdout + r.stderr).rstrip()
        for line in out.splitlines():
            if line.startswith(("[PASS]", "[FAIL]", "====", "!!")) or "Error" in line:
                print("  " + line)
        node_fail = sum(1 for line in out.splitlines() if line.startswith("[FAIL]"))
        chk("N node 真跑全部通过", r.returncode == 0 and "ALL PASS" in out and not node_fail,
            f"rc={r.returncode} 未通过 {node_fail}")
        if "ALL PASS" not in out:
            print(out[-1500:])
    n_fail = sum(1 for ok in FAILS if not ok)
    print(f"\n==== {len(FAILS) - n_fail}/{len(FAILS)} 通过(node: {node}) ====")
    return 1 if n_fail else 0


if __name__ == "__main__":
    sys.exit(main())
