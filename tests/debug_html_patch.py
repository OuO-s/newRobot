#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""index.html 补丁: 流水线「点位调试」(2026-12-22)的调试栏 + 帮助条目 + app.js 版本号。
配套 tests/debug_appjs_patch.py(先打那个,再打这个)。
用法: /usr/bin/python3 tests/debug_html_patch.py [web 根目录] [旧的 app.js 版本号]
  旧版本号缺省 20261215-calpar(打补丁时线上的值);被别人提过就把它当第二个参数传进来
打过一次再打会直接拒绝。静态文件写下去即生效: 调试栏默认 display:none, app.js 在
配置载荷里看到 debug 块(网页服务已重启到新版)才把它显示出来。"""
import sys
from pathlib import Path

ROOT = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(__file__).resolve().parent.parent
NEW_VER = "20261222-wpdebug"
OLD_VER = sys.argv[2] if len(sys.argv) > 2 else "20261215-calpar"
P = ROOT / "static" / "index.html"
s = P.read_text(encoding="utf-8")
assert 'id="flDbgL"' not in s, "index.html 已经打过点位调试补丁"


def once(marker: str) -> int:
    assert s.count(marker) == 1, f"锚点命中 {s.count(marker)} 次(应 1): {marker[:50]!r}"
    return s.index(marker)


def bar(arm: str, k: str) -> str:
    """一条臂的调试栏(静态标记;内容由 app.js flDbgRender 填)。不含 emoji。"""
    jog = "".join(
        f'              <button class="jog-btn" data-op="dbgjog" data-arm="{arm}" '
        f'data-key="{a}{sg}" title="{d}">{a.upper()}{"+" if sg == "+" else "-"}</button>\n'
        for a, d in (("x", "沿所选坐标系的 X"), ("y", "Y"), ("z", "Z"),
                     ("rx", "绕所选坐标系的 X 轴"), ("ry", "绕 Y 轴"), ("rz", "绕 Z 轴"))
        for sg in ("-", "+"))
    return f'''        <!-- 点位调试(2026-12-22): 逐点停到含启动 Δ 的实跑位置 → 微调 → 扣 Δ 记录。
             内容由 app.js flDbgRender 填;网页服务还没重启到新版(配置载荷里没有 debug 块)时整条栏不出 -->
        <div id="flDbg{k}" style="display:none;border:1px dashed #6db4ff;border-radius:6px;padding:6px 10px;margin:6px 0;font-size:13px;">
          <div class="row" style="margin:0;gap:8px;">
            <b>点位调试</b>
            <button data-op="dbgstart" data-arm="{arm}" data-pbvs="1" title="按流水线同一段代码先做一次启动 PBVS 定标(臂回观察位 → 测码 → 修正,约十秒,臂会动),之后每个路点的「到这」停在含 Δ 的实跑位置、「覆盖」自动扣掉 Δ 再存">开始调试·带 PBVS</button>
            <button data-op="dbgstart" data-arm="{arm}" data-pbvs="0" title="不做 PBVS: 臂不动、Δ=0,「到这」停在原示教点、「覆盖」按当前位姿原样记 —— 第一次录位置、还没录参考时用这个">开始调试·不开 PBVS</button>
            <button data-op="dbgrecal" data-arm="{arm}" hidden title="重新做一次启动 PBVS 定标(臂会动)">重新定标</button>
            <button data-op="dbgadopt" data-arm="{arm}" hidden title="沿用右臂调试会话定标出的 Δ(方案里勾了『左臂沿用右臂启动误差』时用;臂不动)">沿用右臂Δ</button>
            <button data-op="dbgstop" data-arm="{arm}" hidden title="走完当前这一段就停(会话保留)">停</button>
            <button data-op="dbgexit" data-arm="{arm}" hidden title="结束点位调试(正在走的动作请求软停;锁存的 Δ 作废)">退出调试</button>
          </div>
          <div id="flDbgState{k}" class="muted" style="margin:2px 0 0;"></div>
          <div id="flDbgPad{k}" hidden>
            <div class="row" style="margin:6px 0 0;gap:8px;">
              <label title="每点一下移动的距离(小于 1mm 低于运动分辨率,接口会拒)">平移步距
                <select id="flDbgStep{k}"><option value="1">1 mm</option><option value="2" selected>2 mm</option><option value="5">5 mm</option><option value="10">10 mm</option></select></label>
              <label title="基座系=沿机械臂基座的 X/Y/Z(本机 Y 是上下、Z 是横向);工具系=沿末端自己的轴(工具 Z 是吸嘴/夹爪的进给方向)">坐标系
                <select id="flDbgFrame{k}"><option value="base">基座系</option><option value="tool">工具系</option></select></label>
              <label title="每点一下转过的角度">旋转步距
                <select id="flDbgRot{k}"><option value="1">1°</option><option value="5">5°</option></select></label>
              <span class="muted">点动到位后, 点该路点行的「覆盖」记录(调试中自动扣 Δ)</span>
            </div>
            <div class="row" style="margin:4px 0 0;gap:4px;">
{jog}            </div>
            <div id="flDbgRead{k}" class="muted" style="margin:4px 0 0;"></div>
          </div>
          <pre id="flDbgLog{k}" class="posebox" hidden style="max-height:120px;margin:6px 0 0;"></pre>
        </div>
'''


a = '        <div id="flActsLeft"></div>\n'
pos = once(a)
s = s[:pos] + bar("armleft", "L") + s[pos:]
a = '        <div id="flActsRight"></div>\n'
pos = once(a)
s = s[:pos] + bar("armright", "R") + s[pos:]

help_item = '''          <li><b>调点位(点位调试)</b>: 臂卡顶部「开始调试·带 PBVS」—— 臂回观察位做一次启动定标(与流水线启动时
            是同一段过程,约十秒),之后每个路点行的「到这」停在<b>实跑位置</b>(含启动 Δ;停在上一点就只走这一段),
            用调试栏里的点动微调后点「覆盖」,自动把 Δ 扣掉再存(下次定标后臂就回到你记录的位置)。
            第一次录位置、还没录参考时用「开始调试·不开 PBVS」。定标之后整机(底盘/升降/腰)不能挪,挪了调试会话自动失效。</li>
'''
a = '          <li><b>联调</b>'
pos = once(a)
s = s[:pos] + help_item + s[pos:]

a = f"app.js?v={OLD_VER}"
pos = once(a)
s = s[:pos] + f"app.js?v={NEW_VER}" + s[pos + len(a):]

P.write_text(s, encoding="utf-8")
print(f"written: {P}  app.js?v={OLD_VER} → {NEW_VER}")
