#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""JS 语法真编译检查(系统 JavaScriptCore, 只编译不执行)。
用法: python3 jsc_check.py 文件.js [文件.js ...]
坑: jsc_context_evaluate 遇到语法错误不返回空, 而是返回 undefined 值 —— 必须每次求值后
取 jsc_context_get_exception, 只看返回值会把错误全放过。所以先自检: 故意写坏的脚本必须报错。"""
import ctypes
import glob
import sys

cands = (glob.glob("/usr/lib/aarch64-linux-gnu/libjavascriptcoregtk-4.0.so*")
         + glob.glob("/usr/lib/x86_64-linux-gnu/libjavascriptcoregtk-4.0.so*"))
if not cands:
    print("!! 找不到 libjavascriptcoregtk-4.0")
    sys.exit(2)
lib = ctypes.CDLL(cands[0])
VP = ctypes.c_void_p
lib.jsc_context_new.restype = VP
lib.jsc_context_evaluate.restype = VP
lib.jsc_context_evaluate.argtypes = [VP, ctypes.c_char_p, ctypes.c_ssize_t]
lib.jsc_context_get_exception.restype = VP
lib.jsc_context_get_exception.argtypes = [VP]
lib.jsc_exception_to_string.restype = ctypes.c_char_p
lib.jsc_exception_to_string.argtypes = [VP]      # 这个函数只收 exception 一个参数(多传 context 会触发库断言并返回空)


def syntax_error(src_text: str):
    """返回语法错误描述(没有则 None)。包进 async 函数体只编译, 不调用。"""
    ctx = lib.jsc_context_new()
    src = ("(async function(){" + src_text + "\n})").encode("utf-8")
    lib.jsc_context_evaluate(ctx, src, len(src))
    exc = lib.jsc_context_get_exception(ctx)
    if not exc:
        return None
    msg = lib.jsc_exception_to_string(exc)
    return msg.decode("utf-8", "replace") if isinstance(msg, bytes) else str(msg)


# ---- 自检: 检查器本身必须能抓到坏脚本, 且不冤枉好脚本 ----
bad = syntax_error("const x = {a: 1,, b: 2}; function f( {")
assert bad and "None" != bad.strip(), f"!! 检查器失效: 坏脚本没有报出真实错误({bad!r})"
bad2 = syntax_error("document.getElementById('a').addEventListener('click', async () => {\n  try {\n}")
assert bad2 and bad2.strip() != "None", f"!! 检查器失效: 少括号的脚本没有报出真实错误({bad2!r})"
good = syntax_error("const a = {b: null}; const v = a?.b ?? 0; `t${v}`; "
                    "const el = document.getElementById('x'); if (el) el.addEventListener('input', () => {});")
assert good is None, good
print(f"自检通过 (坏脚本报错: {bad.splitlines()[0][:70]}…; 好脚本通过)")

rc = 0
for path in sys.argv[1:]:
    err = syntax_error(open(path, encoding="utf-8").read())
    if err:
        rc = 1
        print(f"[FAIL] {path}\n{err}")
    else:
        print(f"[PASS] {path} 语法正确")
sys.exit(rc)
