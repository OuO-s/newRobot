#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""『校准期间左臂限速并行』(gate.left_cal_speed_pct,2026-12-15)前端逻辑回归。

复用 tests/test_two_level_front.py 的迷你 DOM(解析 innerHTML)与 test_linear_front.py
的取段办法,把 app.js 相关代码段截出来在 node 里真跑:
  - flCalPar 生效判据与后端 FlowRunner.cal_source 同判(8 种配置)
  - 左臂动作列表按模式现算: 限速标注 / 升降台等校准 / 『沿用右臂启动误差』从轮首框
    挪到视觉吸取之后 / 没勾沿用时的提醒 / 『校准期间左臂不动』优先 / 默认不变
  - 参数卡输入框: 回填与保存两行语句真的读写了 flLeftCalSpeed
自带对照: 把"限速并行时轮首不再出沿用标注"那一行改坏,对应用例必须红。
node 本机没有全局安装,用 VS Code / Cursor 远程 server 自带的那个。
用法: python3 tests/test_calpar_front.py [app.js 路径 [index.html 路径]](缺省=线上文件)"""
import re
import subprocess
import sys
from pathlib import Path

WEB = Path(__file__).resolve().parents[1]
APP_JS = Path(sys.argv[1]) if len(sys.argv) > 1 else WEB / "static" / "app.js"
INDEX_HTML = Path(sys.argv[2]) if len(sys.argv) > 2 else WEB / "static" / "index.html"
# 版本号只要不是"这次改 app.js 之前的旧值"即可(不钉死具体名字,别的功能也会提版本号)
STALE_JS = {"20261209-alerts", "20261210-twolevel", "20261210-twolevel2",
            "20261210-linear", "20261210-straight", "20261211-avoidgate",
            "20261212-aimbbox"}

# 迷你 DOM / find_node / _block / API_NAMES 取自 test_two_level_front.py(不另维护一份)
import importlib.util                                                        # noqa: E402

_spec = importlib.util.spec_from_file_location(
    "_twf", Path(__file__).with_name("test_two_level_front.py"))
_twf = importlib.util.module_from_spec(_spec)
_sys_argv = sys.argv
sys.argv = ["x"]
_spec.loader.exec_module(_twf)
sys.argv = _sys_argv
DOM = _twf.HARNESS.split("// ============================ 场景")[0]
BLOCK = ("// ---- 双仓示教(右臂 B3/B4/B5)", "document.getElementById('flActsLeft')")

SCENES = r"""
// ============================ 场景 ============================
let failed = 0;
async function run(name, verify) {
  reset();
  try { await verify(); console.log('[PASS] ' + name); }
  catch (e) { failed++; console.log('[FAIL] ' + name + '  → ' + String(e.message).split('\n')[0]); }
}
const wp = (x) => ({ joints_deg: [x, 0, 0, 0, 0, 0, 0], created: '2026-12-10 10:00:00',
                     end_pose: { position: [x / 1000, 0, 0], orientation: [0, 0, 0, 1] } });
const act = (wps, extra) => ({ title: 't', waypoints: wps, speed: null, vacuum: null,
                               ...(extra || {}) });
// 流水线3 形态: 裁剪编排开 + 右臂记了观察位与参考(启动时会做 PBVS)
function cfg(gate = {}, r = {}) {
  const rr = Object.assign({ actions: {
    B0_pre: act([]), B1_approach: act([]), B2_pick: act([wp(1), wp(2)]),
    B3_transfer: act([wp(10)]), B4_place: act([wp(20)]), B5_extra: act([wp(60)]) },
    bins: { enabled: false, rounds_per: 2, only: 'auto', two_level: { L: false, R: false } },
    align: { enabled: true, ref: { p_base: [0, 0, 0] },
             obs_pose: { joints_deg: [1, 2, 3, 0, 0, 0, 0] } },
    align2: { enabled: false }, post_grippers: {} }, r);
  return {
    cutter: { enabled: true, middle_revs: 10 }, gate: Object.assign({ mode: 'startup' }, gate),
    safety: {},
    arms: { armleft: { actions: { A1_transfer: act([wp(1)]), A2_place: act([wp(2), wp(3)]) },
                       align: { enabled: false }, post_grippers: {} },
            armright: rr },
  };
}
const render = c => { const el = mkEl('div'); REG.flActsLeft = el;
  flRenderActions('armleft', 'flActsLeft', { config: c, post_grip_slots: {} }); return el; };
const txt = el => el.textContent.replace(/\s+/g, ' ');
const CAP = '校准期间左臂限速 ';
const ADOPT = '沿用右臂启动误差(自动 · 仅首轮,吸完第①摞、去 A2 放料之前)';
const PICK = '视觉吸取(自动';
const has = (s, x) => { assert(s.includes(x), '缺「' + x + '」'); };
const none = (s, x) => { assert(!s.includes(x), '不该有「' + x + '」'); };

(async () => {
  // ---- F1 生效判据 ----
  const base = cfg();
  const on = cfg({ left_cal_speed_pct: 30 });
  assert.strictEqual(flCalPar(base), false);
  assert.strictEqual(flCalPar(on), true);
  assert.strictEqual(flCalPar(cfg({ left_cal_speed_pct: 30, left_wait_cal: true })), false);
  assert.strictEqual(flCalPar(cfg({ left_cal_speed_pct: 30, mode: 'verify' })), false);
  assert.strictEqual(flCalPar(cfg({ left_cal_speed_pct: 30 }, { align: { enabled: false,
    ref: { p_base: [0] }, obs_pose: {} } })), false);
  assert.strictEqual(flCalPar(cfg({ left_cal_speed_pct: 30 }, { align: { enabled: true,
    obs_pose: {} } })), false);
  assert.strictEqual(flCalPar(cfg({ left_cal_speed_pct: 0 })), false);
  assert.strictEqual(flCalPar(cfg({}, { actions: { B2_pick: act([]) },
    align: { enabled: true, ref: { p_base: [0] }, obs_pose: {} } })), false);
  assert.strictEqual(flCalPar({ gate: { mode: 'startup' }, arms: base.arms }), false);
  assert.strictEqual(flCalPar({ gate: {}, arms: {} }), false);
  assert.strictEqual(flCalPar(null), false);
  console.log('[PASS] F1 flCalPar 与后端同判: 默认/0 关;30 开;左臂不动优先;非 startup;'
              + 'PBVS 停用/无参考/B2 无路点/老方案/空配置 都不生效');

  await run('F2 限速并行+沿用: 轮首框出限速标注与"升降台等校准";沿用标注挪到视觉吸取之后', async () => {
    const el = render(cfg({ left_cal_speed_pct: 30, share_startup: true }));
    const s = txt(el), top = txt(el.nodes[0]);      // 第一个子节点=轮首框
    has(top, CAP + '30%');
    has(top, '(首轮先等右臂启动 PBVS 校准收尾)');
    has(top, '启动前预检已确认在最高点时免动');
    none(top, '沿用右臂启动误差');                    // 轮首不再沿用
    const iPick = s.indexOf(PICK), iAdopt = s.indexOf(ADOPT);
    assert(iPick >= 0 && iAdopt > iPick, `沿用标注应排在视觉吸取之后(${iPick}/${iAdopt})`);
    has(s, '第①摞在校准前吸不到');
    none(s, 'A2 按示教位放');
  });
  await run('F3 限速并行+没勾沿用: 提示 A2 按示教位放,不出沿用标注', async () => {
    const s = txt(render(cfg({ left_cal_speed_pct: 45 })));
    has(s, CAP + '45%');
    has(s, 'A2 按示教位放');
    none(s, ADOPT);
  });
  await run('F4 默认(没填)不变: 没有限速标注;勾了沿用时沿用标注仍在轮首框', async () => {
    const s = txt(render(cfg({ share_startup: true }))), top0 = txt(render(cfg({ share_startup: true })).nodes[0]);
    none(s, CAP);
    none(s, ADOPT);
    has(top0, '沿用右臂启动误差');
    const s2 = txt(render(cfg()));
    none(s2, CAP); none(s2, '沿用右臂启动误差'); none(s2, 'A2 按示教位放');
    none(s2, '(首轮先等右臂启动 PBVS 校准收尾)');
  });
  await run('F5 『校准期间左臂不动』优先: 出"等右臂校准完",不出限速标注', async () => {
    const s = txt(render(cfg({ left_cal_speed_pct: 30, left_wait_cal: true,
                               share_startup: true })));
    has(s, '等右臂校准完');
    none(s, CAP);
    has(txt(render(cfg({ left_cal_speed_pct: 30, left_wait_cal: true,
                         share_startup: true })).nodes[0]), '沿用右臂启动误差');
  });
  await run('F6 右臂启动时不做 PBVS(停用): 前端也不出限速标注', async () => {
    const s = txt(render(cfg({ left_cal_speed_pct: 30, share_startup: true },
                              { align: { enabled: false, ref: { p_base: [0] },
                                         obs_pose: { joints_deg: [1] } } })));
    none(s, CAP); none(s, ADOPT);
  });

  // ---- F7 参数卡: 回填 / 保存 两行语句 ----
  await run('F7 参数卡输入框: 回填读 gate.left_cal_speed_pct(老方案=0),保存把它随闸门参数提交', async () => {
    REG.flLeftCalSpeed = mkEl('input');
    let g = { left_cal_speed_pct: 30 };
    /*__LOAD__*/
    assert.strictEqual(REG.flLeftCalSpeed.value, 30);
    g = {};
    /*__LOAD__*/
    assert.strictEqual(REG.flLeftCalSpeed.value, 0);
    g = { left_cal_speed_pct: 0 };
    /*__LOAD__*/
    assert.strictEqual(REG.flLeftCalSpeed.value, 0);
    for (const [typed, want] of [['30', 30], ['', 0], ['0', 0], ['45', 45]]) {
      REG.flLeftCalSpeed.value = typed;
      const body = { gate: { left_cal_speed_pct: /*__SAVE__*/ } };
      assert.strictEqual(body.gate.left_cal_speed_pct, want, `输入 ${JSON.stringify(typed)}`);
    }
  });
  console.log(failed ? `\n==== ${failed} 项未通过 ====` : '\n==== ALL PASS ====');
  process.exit(failed ? 1 : 0);
})();
"""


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
    chk("H1 index.html 的 app.js 版本号已升", len(ver) == 1 and ver[0] not in STALE_JS,
        str(ver))
    m_input = re.search(r'<label title="[^"]*">校准期间左臂限速% '
                        r'<input id="flLeftCalSpeed" type="number" min="0" max="100"[^>]*>'
                        r'</label>', html)
    chk("H2 index.html 参数卡有『校准期间左臂限速%』数字输入框(0~100, id=flLeftCalSpeed)",
        bool(m_input))
    m_load = re.search(r"^\s*(document\.getElementById\('flLeftCalSpeed'\)\.value = g\.left_cal_speed_pct \?\? 0);$",
                       js, re.M)
    m_save = re.search(r"left_cal_speed_pct: (\+document\.getElementById\('flLeftCalSpeed'\)"
                       r"\.value \|\| 0),", js)
    chk("H3 app.js 参数卡回填 + 保存两行都在(随『保存』那张卡提交)", bool(m_load and m_save))
    chk("H4 等待相位徽章: wait_pbvs_share 有中文名",
        re.search(r"wait_pbvs_share: '[^']+',", js) is not None)
    try:
        block = _twf._block(js, *BLOCK)
        # 左臂动作列表用到的两段常量定义在取段起点之前(视觉吸取的步骤说明),一并带上
        pre = "\n".join(m.group(0) for m in re.finditer(
            r"^const FL_PICK_STEPS(?:_CUT)? = \[.*?^\];", js, re.M | re.S))
        chk("H5a 取段之前的两段常量(FL_PICK_STEPS / FL_PICK_STEPS_CUT)取得出来",
            pre.count("const FL_PICK_STEPS") == 2)
        block = pre + "\n" + block
        chk("H5 app.js 代码段取得出来(含新函数与渲染入口)",
            all(k in block for k in ("function flCalPar(cfg)", "function flAdoptBox(r)",
                                     "function flRoundStartBox(r)", "put(flAdoptBox(r));",
                                     "function flRenderActions(")))
    except SystemExit as e:
        block = ""
        chk("H5 app.js 代码段取得出来", False, str(e))
    if block and m_load and m_save:
        api_lines = [line for line in js.splitlines()
                     if re.match(r"\s+((?:%s|flLinear)):\s+.*,$" % "|".join(_twf.API_NAMES),
                                 line)]
        scenes = (SCENES.replace("/*__LOAD__*/",                                 # 回填语句原样搬进场景
                                 "void (g => {" + m_load.group(1) + "})(g); ")
                        .replace("/*__SAVE__*/", m_save.group(1) + ","))   # 保存表达式原样搬进场景
        script = (DOM.replace("/*__API__*/", "const API = {\n" + "\n".join(api_lines) + "\n};")
                  .replace("/*__BLOCK__*/", block) + scenes)
        rc, out = run_node(node, script)
        for line in out.splitlines():
            if line.startswith(("[PASS]", "[FAIL]", "====", "!!")) or "Error" in line:
                print("  " + line[:260])
        n_fail = sum(1 for line in out.splitlines() if line.startswith("[FAIL]"))
        chk("N node 真跑全部通过", rc == 0 and "ALL PASS" in out and not n_fail,
            f"rc={rc} 未通过 {n_fail}")
        if "ALL PASS" not in out:
            print(out[-1500:])
        # 自带对照: 把"限速并行时轮首不再出沿用标注"改坏 → F2 必须红
        bad = (DOM.replace("/*__API__*/", "const API = {\n" + "\n".join(api_lines) + "\n};")
               .replace("/*__BLOCK__*/",
                        block.replace("if (startup && g.share_startup && !par)",
                                      "if (startup && g.share_startup)"))
               + SCENES.replace("/*__LOAD__*/", ";").replace("/*__SAVE__*/", "0,"))
        rc2, out2 = run_node(node, bad)
        chk("M 对照: 轮首沿用标注的 !par 去掉后 F2 抓到",
            rc2 != 0 and "[FAIL] F2" in out2, f"rc={rc2}")
    n_fail = sum(1 for ok in FAILS if not ok)
    print(f"\n==== {len(FAILS) - n_fail}/{len(FAILS)} 通过(node: {node}; app.js={APP_JS}) ====")
    return 1 if n_fail else 0


if __name__ == "__main__":
    sys.exit(main())
