#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""动作『直线到达』复选框(actions.<动作>.linear,2026-12-10)前端逻辑回归: 复用
tests/test_two_level_front.py 的迷你 DOM(解析 innerHTML),把 app.js 相关代码段截出来
在 node 里真跑 —— 普通动作行与双仓动作标题行都有「直线」复选框、按配置回填、
change 即保存(click 不存)、保存失败弹回原状。
自带对照: 把弹回那一行去掉后对应用例必须红。
node 本机没有全局安装,用 VS Code / Cursor 远程 server 自带的那个。
用法: python3 tests/test_linear_front.py [app.js 路径 [index.html 路径]](缺省=线上文件)"""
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
# 版本号只要不是"这次改 app.js 之前的旧值"即可(不钉死具体名字,别的功能也会提版本号)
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


# 迷你 DOM 与桩取自 test_two_level_front.py(同一个文件里的同一段,不另维护一份)
import importlib.util                                                        # noqa: E402

_spec = importlib.util.spec_from_file_location(
    "_tlf", Path(__file__).with_name("test_two_level_front.py"))
_tlf = importlib.util.module_from_spec(_spec)
_sys_argv, _spec_name = sys.argv, _tlf.__dict__.get("__name__")
sys.argv = ["x"]
_spec.loader.exec_module(_tlf)
sys.argv = _sys_argv
DOM = _tlf.HARNESS.split("// ============================ 场景")[0]
DOM = DOM.replace("let CFG = null,", "let POST_ERR = '';\nlet CFG = null,").replace(
    "const post = async (url, body) => {\n"
    "  posts.push([url, JSON.parse(JSON.stringify(body || {}))]); return { ok: true, count: 7 }; };",
    "const post = async (url, body) => {\n"
    "  if (POST_ERR) throw new Error(POST_ERR);\n"
    "  posts.push([url, JSON.parse(JSON.stringify(body || {}))]); return { ok: true, count: 7 }; };")
assert "if (POST_ERR)" in DOM

SCENES = r"""
// ============================ 场景 ============================
let failed = 0;
async function run(name, verify) {
  reset();
  POST_ERR = '';
  try { await verify(); console.log('[PASS] ' + name); }
  catch (e) { failed++; console.log('[FAIL] ' + name + '  → ' + String(e.message).split('\n')[0]); }
}
const wp = (x) => ({ joints_deg: [x, 0, 0, 0, 0, 0, 0],
                     end_pose: { position: [x / 1000, 0, 0], orientation: [0, 0, 0, 1] } });
const act = (wps, extra) => ({ title: 't', waypoints: wps, speed: null, vacuum: null,
                               ...(extra || {}) });
function cfg(lin = {}) {
  return {
    cutter: { enabled: true }, gate: { mode: 'startup' }, safety: {},
    arms: {
      armleft: { actions: { A1_transfer: { waypoints: [wp(1)] }, A2_place: { waypoints: [] } },
                 align: {} },
      armright: {
        actions: { B0_pre: act([]), B1_approach: act([]), B2_pick: act([wp(1)]),
                   B3_transfer: act([wp(10), wp(11), wp(12)],
                                    { bins: { split: 2, tail: [wp(13)], low: { L: [], R: [] } },
                                      linear: !!lin.B3 }),
                   B4_place: act([wp(20)], { bins: { split: 0, tail: [wp(30)], low: { L: [], R: [] } },
                                             linear: !!lin.B4 }),
                   B5_extra: act([wp(60)], { bins: { split: 0, tail: [wp(61)], low: { L: [], R: [] } } }) },
        bins: { enabled: true, rounds_per: 2, only: 'auto', two_level: { L: false, R: false } },
        align: {}, align2: {}, post_grippers: {},
      },
    },
  };
}
const render = c => { CFG = { config: c }; const el = mkEl('div'); REG.flActsRight = el;
  flRenderActions('armright', 'flActsRight', { config: c, post_grip_slots: {} }); return el; };
const click = (b, type = 'click') => flHandleAction({ type, target: b });
const txt = el => el.textContent.replace(/\s+/g, ' ');
const lin = (el, name) => el.querySelectorAll('[data-op="lin"]').find(b => b.dataset.act === name);

(async () => {
  let el = render(cfg({ B4: true }));
  await run('F1 右臂 6 个动作行各有一个「直线」复选框;按配置回填(B4 勾、B3 不勾)', async () => {
    assert.strictEqual(el.querySelectorAll('[data-op="lin"]').length, 6);
    assert.strictEqual(lin(el, 'B4_place').checked, true);
    assert.strictEqual(lin(el, 'B3_transfer').checked, false);
    assert.strictEqual(lin(el, 'B2_pick').checked, false);
  });
  await run('F1b 老方案/配置里没有 linear 键 = 未勾', async () => {
    const e2 = render(cfg());
    assert([...e2.querySelectorAll('[data-op="lin"]')].every(b => b.checked === false));
  });
  await run('F1c 双仓动作标题行与普通行里,复选框都排在「真空」下拉之前', async () => {
    for (const n of ['B4_place', 'B3_transfer', 'B2_pick']) {
      const row = txt(lin(el, n).closest('.row'));
      assert(row.indexOf('直线') < row.indexOf('真空') && row.indexOf('直线') >= 0, n);
    }
  });
  await run('F2 click 事件不保存(click 先到,change 才存)', async () => {
    const b = lin(el, 'B3_transfer');
    b.checked = true;
    await click(b, 'click');
    assert.strictEqual(posts.length, 0);
  });
  await run('F2b change → POST /api/flow/action/linear {arm, action, linear} + 提示', async () => {
    const b = lin(el, 'B3_transfer');
    b.checked = true;
    await click(b, 'change');
    assert.deepStrictEqual(posts, [['/api/flow/action/linear',
                                    { arm: 'armright', action: 'B3_transfer', linear: true }]]);
    assert(toasts[0][0].includes('B3 已改为直线到达'), JSON.stringify(toasts));
    reset();
    b.checked = false;
    await click(b, 'change');
    assert.deepStrictEqual(posts[0][1], { arm: 'armright', action: 'B3_transfer', linear: false });
    assert(toasts[0][0].includes('已改回关节回放'), JSON.stringify(toasts));
  });
  await run('F3 保存失败(旧后端 404): 复选框弹回原状 + 红色提示', async () => {
    POST_ERR = 'Not Found';
    const b4 = lin(el, 'B4_place');
    b4.checked = false;
    await click(b4, 'change');
    assert.strictEqual(b4.checked, true, '应弹回勾选');
    assert.deepStrictEqual(toasts, [['Not Found', 'error']]);
    assert.strictEqual(posts.length, 0);
  });
  console.log(failed ? `\n==== ${failed} 项未通过 ====` : '\n==== ALL PASS ====');
  process.exit(failed ? 1 : 0);
})();
"""


def run_node(node, script):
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

    ver = re.findall(r'src="/static/app\.js\?v=([^"]+)"', html)
    chk("H1 index.html 的 app.js 版本号已升", len(ver) == 1 and ver[0] not in STALE_JS,
        str(ver))
    api_lines = [line for line in js.splitlines()
                 if re.match(r"\s+((?:%s|flLinear)):\s+.*,$" % "|".join(_tlf.API_NAMES), line)]
    chk("H2 app.js API 表有 flLinear(POST /api/flow/action/linear)",
        len(api_lines) == len(_tlf.API_NAMES) + 1
        and any("flLinear:" in l and "/api/flow/action/linear" in l for l in api_lines),
        f"{len(api_lines)} 行")
    chk("H3 两类动作行都插了复选框(data-op=\"lin\" 出现 2 处)",
        js.count('data-op="lin"') == 2, str(js.count('data-op="lin"')))
    try:
        block = _tlf._block(js, *_tlf.BLOCK)
        chk("H4 app.js 代码段取得出来(含 lin 分支)", "op === 'lin'" in block
            and "flTwoLevelBlock" in block)
    except SystemExit as e:
        block = ""
        chk("H4 app.js 代码段取得出来", False, str(e))
    script = (DOM.replace("/*__API__*/", "const API = {\n" + "\n".join(api_lines) + "\n};")
              .replace("/*__BLOCK__*/", block) + SCENES)
    if block:
        rc, out = run_node(node, script)
        for line in out.splitlines():
            if line.startswith(("[PASS]", "[FAIL]", "====", "!!")) or "Error" in line:
                print("  " + line[:260])
        n_fail = sum(1 for line in out.splitlines() if line.startswith("[FAIL]"))
        chk("N node 真跑全部通过", rc == 0 and "ALL PASS" in out and not n_fail,
            f"rc={rc} 未通过 {n_fail}")
        if "ALL PASS" not in out:
            print(out[-1200:])
        # 自带对照: 去掉"没存上就弹回"那一行 → F3 必须红
        bad = DOM.replace("/*__API__*/", "const API = {\n" + "\n".join(api_lines) + "\n};") \
                 .replace("/*__BLOCK__*/",
                          block.replace("btn.checked = !btn.checked;", ""))
        rc2, out2 = run_node(node, bad + SCENES)
        chk("M 对照: 去掉失败弹回后 F3 抓到", rc2 != 0 and "[FAIL] F3" in out2, f"rc={rc2}")
    n_fail = sum(1 for ok in FAILS if not ok)
    print(f"\n==== {len(FAILS) - n_fail}/{len(FAILS)} 通过(node: {node}; app.js={APP_JS}) ====")
    return 1 if n_fail else 0


if __name__ == "__main__":
    sys.exit(main())
