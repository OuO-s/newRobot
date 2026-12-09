#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""app.js 安全改写(2026-12-09): webapp 的 static/ 由服务直接从盘上提供,写下去即生效 ——
盘上出现语法错误的 app.js 会让当时刷新页面的人整页脚本失效。所以改 app.js 一律:
  改到临时文件 → node 真编译 → 原子替换(os.replace);编译不过就不写。
用法(在 tianlian_webapp 目录下):
  /usr/bin/python3 tests/js_safe_edit.py <改写脚本.py>
改写脚本里对变量 s(读自 static/app.js 的全文)做替换,替换前自己 assert 命中次数,例如:
  old = "…"; new = "…"; assert s.count(old) == 1; s = s.replace(old, new)
改完记得提 index.html 里 app.js?v= 的版本号(浏览器才不用缓存)。"""
"""app.js 安全改写(静态文件即时生效,盘上不留坏文件):
改到临时文件 → node 真编译 → 原子替换。用法: js_safe.py <改写脚本.py>
改写脚本里对变量 s(读自 static/app.js 的全文)做替换,必须断言命中次数。"""
import glob
import os
import subprocess
import sys

src = "static/app.js"
s = open(src, encoding="utf-8").read()
g = {"s": s}
exec(compile(open(sys.argv[1], encoding="utf-8").read(), sys.argv[1], "exec"), g)
out = g["s"]
tmp = src + ".tmp"
open(tmp, "w", encoding="utf-8").write(out)
node = sorted(glob.glob(os.path.expanduser(
    "~/.vscode-server/cli/servers/Stable-*/server/node")), key=os.path.getmtime,
    reverse=True)[0]
r = subprocess.run([node, "-e",
                    "const fs=require('fs');try{new Function(fs.readFileSync("
                    "process.argv[1],'utf8'));console.log('compiled')}catch(e)"
                    "{console.log('SYNTAX ERROR '+e.message);process.exit(1)}", tmp],
                   capture_output=True, text=True)
if r.returncode != 0:
    os.unlink(tmp)
    print("!! 没写入(语法错误):", r.stdout.strip(), r.stderr.strip()[:300])
    sys.exit(1)
os.replace(tmp, src)
print("written & compiled:", r.stdout.strip(), len(out), "bytes")
