#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""collect_yolo.py 相机流热切换离线回归(2026-12-04)。

用假 hub(按 fd_cameras_hub_node.cpp / depth_lease_manager.cpp 的语义模拟:
管线只在「深度硬件流要开/要关」翻转时重启;租约一角色一持有者、只认
client_id;心跳续租)跑真实的 switch_stream / restore_stream / main,核:
  ① 任何场景都不会以出不了深度的档位请求深度流(真机上相机必起流失败);
  ② 退出后流回到原档,替放的租约还给了原持有者;不许动的一下没动;
  ③ 接管记录 /tmp/collect_yolo_takeover.json 的生灭(kill -9 后 --restore 靠它)。
不连相机/网页/ROS。用法: /usr/bin/python3 -I tests/test_collect_yolo_switch.py"""
import contextlib
import io
import os
import shutil
import site
import subprocess
import sys
import tempfile
import types
from pathlib import Path

sys.path.append(site.getusersitepackages())     # -I 隔离模式下补回依赖目录
os.environ["COLLECT_YOLO_BOOTSTRAPPED"] = "1"   # 导入时别让自举 re-exec
WEB = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(WEB))


class _Req:
    def __init__(self, **kw):
        self.__dict__.update(kw)


_srv = types.ModuleType("fd_msgs.srv")           # fd_msgs 桩:只要 Request 吃关键字
for _n in ("GetParam", "SetParam", "SetCameraDepthLease"):
    setattr(_srv, _n, types.SimpleNamespace(Request=_Req))
sys.modules["fd_msgs"] = types.ModuleType("fd_msgs")
sys.modules["fd_msgs"].srv = _srv
sys.modules["fd_msgs.srv"] = _srv

import numpy as np                               # noqa: E402

import collect_yolo as c                         # noqa: E402

RESULTS = []


def report(name, ok, info=""):
    RESULTS.append((name, bool(ok)))
    print(f"[{'PASS' if ok else 'FAIL'}] {name}  {info}")


TMP = Path(tempfile.mkdtemp(prefix="yoloswitch_"))
c.EDGE_SETTLE_S = 0.0                            # 不真等管线起流
c.JOURNAL = TMP / "takeover.json"
ORIG, W, N = (640, 480), "webapp_pick_2003", "webapp_flow_2003"


class Resp:
    def __init__(self, **kw):
        self.__dict__.update(kw)


class FakeHub(c.HubParams):
    """假 hub,带虚拟时钟。pipe=(宽,高,深度硬件流开);events 记每次管线
    重启/租约变更;invalid = 以出不了深度的档位请求深度流的次数(真机必
    起流失败)。忠实点:① 管线在跑时只有深度硬件流翻转才重启;② 管线没
    起来时(起流失败后/沿触发)要过了 next_retry 才尝试起流,退避 5s。"""

    def __init__(self, w=640, h=480, ed=False, ead=False, lease=None, beating=(), fail=()):
        self.role, self.module = "left", c.PARAM_MODULE["left"]
        self.client_id = "collect_yolo_1"
        self._get, self._set, self._lease = "get", "set", "lease"
        self.params = {"width": w, "height": h, "enable_depth": ed,
                       "enable_align_depth": ead}
        self.lease, self.beating, self.fail = lease, set(beating), set(fail)
        self.events, self.invalid = [], 0
        self.vtime, self.next_retry = 0.0, 0.0
        self.pipe = (w, h, bool(lease or ed or ead))

    def settle(self):
        """hub 相机循环走一步。"""
        hw = bool(self.lease or self.params["enable_depth"]
                  or self.params["enable_align_depth"])
        if self.pipe is not None:
            if self.pipe[2] == hw:
                return                              # 在跑且深度没翻:改分辨率也不重启
            self.pipe = None                        # 沿:先停,再走下面的起流
        if self.vtime < self.next_retry:
            return
        w, h = self.params["width"], self.params["height"]
        if hw and not c.depth_capable(w, h):
            self.invalid += 1
            self.events.append(("起流失败", w, h))
            self.next_retry = self.vtime + 5.0
        elif (w, h) in self.fail:
            self.events.append(("起流失败", w, h))
            self.next_retry = self.vtime + 5.0
        else:
            self.pipe = (w, h, hw)
            self.events.append(("重启", w, h, hw))

    def _call(self, cli, req, what, timeout_s=8.0):
        self.vtime += 0.1                           # 一次服务往返
        if cli == "get":
            v = self.params.get(req.key)
            return Resp(found=v is not None, bool_value=bool(v),
                        int32_value=int(v or 0), success=True, message="")
        if cli == "set":
            self.params[req.key] = (req.int32_value if req.type == 3 else req.bool_value)
            self.settle()
            return Resp(success=True, message="")
        if req.enable:
            if self.lease is not None and self.lease != req.client_id:
                return Resp(success=False, message=f"role 0 held by {self.lease}")
            self.lease = req.client_id
            self.events.append(("拿租约", req.client_id))
            self.settle()
            return Resp(success=True, message="lease acquired")
        if self.lease == req.client_id:
            self.lease = None
            self.events.append(("放租约", req.client_id))
            self.settle()
        return Resp(success=True, message="lease released")

    def _wait_size(self, topic, msg_type, want, timeout_s):
        """等流 = 时间往前走,每 0.1s 让 hub 循环跑一步(覆盖 5s 重试退避)。"""
        end = self.vtime + timeout_s
        while True:
            if self.pipe is not None:
                return self.pipe[:2] == want         # 在跑但档不对:再等也不会变
            if self.vtime >= end:
                return False
            self.vtime += 0.1
            self.settle()

    def wait_stream(self, wh, timeout_s=60.0):
        return self._wait_size("", None, wh, timeout_s)

    wait_first_frame = wait_stream                  # 假 hub 里 camera_info 与帧同步到

    def lease_clients(self, wait_s=0.0):
        return set(self.beating)


class FakeSession:
    """采集会话替身:按 hub 当前管线尺寸给一帧黑图。"""

    def __init__(self, role, client_prefix=""):
        self.role = role

    def start(self, need_depth=True):
        return {"role": self.role, "color_ok": True, "depth_ok": False,
                "intrinsics": None, "waited_s": 0.1}

    def grab_color(self, timeout_s=10.0):
        w, h, _ = HUB.pipe
        return {"color": np.zeros((h, w, 3), dtype=np.uint8)}

    def stop(self):
        pass


HUB = None
c.DepthSession = FakeSession
c.ensure_ros_env = lambda: None


@contextlib.contextmanager
def quiet():
    buf = io.StringIO()
    old_argv = sys.argv
    with contextlib.redirect_stdout(buf):
        try:
            yield buf
        finally:
            sys.argv = old_argv


def run_main(argv, hub, busy=""):
    """跑一遍真实 main(),返回输出文本。busy: ""=网页空闲 / 文字=网页在忙 / None=网页不通。"""
    global HUB
    HUB = hub
    c.HubParams = lambda role: hub
    c.webapp_busy = lambda: busy
    with quiet() as buf:
        sys.argv = ["collect_yolo.py"] + [str(a) for a in argv]
        c.main()
    return buf.getvalue()


def restored(hub, lease=None, ed=False, ead=False):
    """流回到原档、参数没被改花、租约是原来的主人。"""
    return (hub.params == {"width": 640, "height": 480, "enable_depth": ed,
                           "enable_align_depth": ead}
            and hub.pipe == (640, 480, bool(lease or ed or ead))
            and hub.lease == lease)


def jpg_wh(out):
    import cv2
    f = next(Path(out).glob("front/*.jpg"))
    im = cv2.imread(str(f))
    return (im.shape[1], im.shape[0])


def case_takeover_free():
    """没人持租约:自己申请→放,共 2 次重启;退出回原档纯彩。"""
    hub = FakeHub()
    out = TMP / "free"
    text = run_main(["--auto", "1", "--out", out], hub)
    report("free: 采到 1080p", jpg_wh(out) == (1920, 1080))
    report("free: 重启序列 = 带深度@640 → 纯彩@1080 → 还原时对折",
           hub.events == [("拿租约", "collect_yolo_1"), ("重启", 640, 480, True),
                          ("放租约", "collect_yolo_1"), ("重启", 1920, 1080, False),
                          ("拿租约", "collect_yolo_1"), ("重启", 640, 480, True),
                          ("放租约", "collect_yolo_1"), ("重启", 640, 480, False)],
           str(hub.events))
    report("free: 退出后回到原档", restored(hub))
    report("free: 无接管记录", not c.JOURNAL.exists())


def case_takeover_idle_webapp():
    """网页空闲会话占着租约(2026-12-04 现场就是这个):替它放 → 采完替它拿回。"""
    hub = FakeHub(lease=W, beating={W})
    out = TMP / "idle"
    text = run_main(["--auto", "1", "--out", out], hub)
    report("idle: 采到 1080p", jpg_wh(out) == (1920, 1080))
    report("idle: 只重启 2 次(替放→1080,归还→640带深度)",
           hub.events == [("放租约", W), ("重启", 1920, 1080, False),
                          ("拿租约", W), ("重启", 640, 480, True)], str(hub.events))
    report("idle: 退出后租约回到网页会话手里", restored(hub, lease=W))
    report("idle: 接管记录已清", not c.JOURNAL.exists())
    report("idle: 提示了接管与归还", "由本脚本接管" in text and f"已归还 {W}" in text)
    report("idle: 全程没以 >720p 请求深度流", hub.invalid == 0)


def case_refuse():
    """不许动别人的租约:一下都没碰,流/参数/租约原样。"""
    for name, hub, busy in (
            ("网页在忙", FakeHub(lease=W, beating={W}), "一步到位吸取"),
            ("网页不通", FakeHub(lease=W, beating={W}), None),
            ("持有者不是网页会话", FakeHub(lease="other_tool_7", beating={"other_tool_7"}), "")):
        before = (dict(hub.params), hub.lease, hub.pipe)
        try:
            run_main(["--auto", "1", "--out", TMP / "refuse"], hub, busy)
            raised = None
        except c.SwitchBusy as e:
            raised = e
        report(f"refuse[{name}]: 拒绝且一下没碰",
               raised is not None and raised.holder == hub.lease
               and hub.events == []
               and (hub.params, hub.lease, hub.pipe) == before)
        report(f"refuse[{name}]: 没留下接管记录", not c.JOURNAL.exists())
    # 强制接管:来路不明的持有者也能替放,退出照样归还
    hub = FakeHub(lease="other_tool_7", beating={"other_tool_7"})
    run_main(["--auto", "1", "--out", TMP / "force", "--takeover"], hub)
    report("refuse: --takeover 强制接管后归还", restored(hub, lease="other_tool_7"))


def case_restore_after_kill():
    """kill -9 残留(停在 1080p、租约被替放)→ --restore 一次重启还原。"""
    hub = FakeHub(w=1920, h=1080, beating={W})
    hub.pipe = (1920, 1080, False)
    c.journal_save("left", ORIG, [W])
    text = run_main(["--restore"], hub)
    report("restore: 流/租约还原,只重启 1 次",
           restored(hub, lease=W)
           and hub.events == [("拿租约", W), ("重启", 640, 480, True)], str(hub.events))
    report("restore: 记录已清", not c.JOURNAL.exists())
    hub = FakeHub()
    text = run_main(["--restore"], hub)
    report("restore: 本来就正常时什么都不做",
           hub.events == [] and restored(hub) and "无需恢复" in text)


def case_newcomer():
    """采集期间有会话插队拿了租约(1080p+深度起不来,流是死的):还原时它让位,
    租约还给原主,全程只有 1 次真正起流。"""
    hub = FakeHub(w=1920, h=1080, lease=N, beating={W, N})
    hub.pipe, hub.next_retry = None, 5.0           # 起流失败后的 5s 重试退避里
    c.journal_save("left", ORIG, [W])
    run_main(["--restore"], hub)
    report("newcomer: 插队者让位,租约回原主",
           restored(hub, lease=W) and hub.invalid == 0
           and hub.events == [("放租约", N), ("拿租约", W), ("重启", 640, 480, True)],
           str(hub.events))


def case_holder_gone():
    """原持有者中途退场(没人可还):回到原档纯彩,租约空着。"""
    hub = FakeHub(w=1920, h=1080)
    hub.pipe = (1920, 1080, False)
    c.journal_save("left", ORIG, [W])             # W 已不发心跳
    run_main(["--restore"], hub)
    report("gone: 回原档纯彩,租约空着,记录已清",
           restored(hub) and not c.JOURNAL.exists(), str(hub.events))


def case_other_res():
    hub = FakeHub()
    run_main(["--auto", "1", "--out", TMP / "r720", "--res", "1280x720"], hub)
    report("res 1280x720: 带深度@720 → 纯彩@720 → 还原",
           jpg_wh(TMP / "r720") == (1280, 720) and restored(hub)
           and hub.events[:4] == [("拿租约", "collect_yolo_1"),
                                  ("重启", 1280, 720, True),
                                  ("放租约", "collect_yolo_1"),
                                  ("重启", 1280, 720, False)]
           and hub.invalid == 0, str(hub.events))

    hub = FakeHub()
    run_main(["--auto", "1", "--out", TMP / "r640", "--res", "640x480"], hub)
    report("res 640x480: hub 默认档,一下不碰",
           jpg_wh(TMP / "r640") == (640, 480) and hub.events == [] and restored(hub))

    hub = FakeHub(fail={(1920, 1200)})             # 这档相机出不来
    try:
        run_main(["--auto", "1", "--out", TMP / "bad", "--res", "1920x1200"], hub)
        ok = False
    except c.SwitchError:
        ok = True
    fails = [i for i, e in enumerate(hub.events) if e[0] == "起流失败"]
    tail = hub.events[fails[-1] + 1:]
    report("res 起不来: 报错并自动回原档(hub 重试读到半截参数也拉得回)",
           ok and restored(hub) and hub.invalid == 0 and len(fails) > 0
           and all(e[1:] == (1920, 1200) for e in hub.events if e[0] == "起流失败")
           and tail == [("重启", 640, 1200, False),      # 宽已改高没改就被重试读到
                        ("拿租约", "collect_yolo_1"), ("重启", 640, 480, True),
                        ("放租约", "collect_yolo_1"), ("重启", 640, 480, False)],
           str(hub.events[-6:]))


def case_depth_always_on():
    """参数常开深度的角色(如 head):不走租约,深度全程不断,档位钳 720p。"""
    hub = FakeHub(ed=True, ead=True)
    run_main(["--auto", "1", "--out", TMP / "head", "--res", "1920x1080"], hub)
    report("常开深度: 钳到 720p,重启 = 纯彩@720 → 带深度@720 → 还原对折",
           jpg_wh(TMP / "head") == (1280, 720) and restored(hub, ed=True, ead=True)
           and hub.invalid == 0
           and [e for e in hub.events if e[0] == "重启"] ==
           [("重启", 1280, 720, False), ("重启", 1280, 720, True),
            ("重启", 640, 480, False), ("重启", 640, 480, True)], str(hub.events))


def case_stone():
    """1080p → 4K 两档都带不了深度:借 640x480 当跳板,深度只在 640 上请求。"""
    hub = FakeHub(w=1920, h=1080)
    hub.pipe = (1920, 1080, False)
    res, takers = c.switch_stream(hub, (3840, 2160))
    report("跳板: 1080p → 4K 且深度只在 640 上请求",
           res == (3840, 2160) and takers == [] and hub.invalid == 0
           and [e for e in hub.events if e[0] == "重启"] ==
           [("重启", 640, 480, True), ("重启", 640, 480, False),
            ("重启", 640, 480, True), ("重启", 3840, 2160, False)], str(hub.events))


def case_sigterm():
    """SIGTERM 变 KeyboardInterrupt:kill 时 finally 里的还原照跑。"""
    code = ("import os, signal, site, sys\n"
            "sys.path.append(site.getusersitepackages())\n"
            f"sys.path.insert(0, {str(WEB)!r})\n"
            "import collect_yolo as c\n"
            "signal.signal(signal.SIGTERM, c._term_to_interrupt)\n"
            "try:\n"
            "    os.kill(os.getpid(), signal.SIGTERM)\n"
            "    print('NOT_CAUGHT')\n"
            "except KeyboardInterrupt:\n"
            "    print('CAUGHT')\n")
    env = dict(os.environ, COLLECT_YOLO_BOOTSTRAPPED="1")
    r = subprocess.run([sys.executable, "-I", "-c", code], env=env,
                       capture_output=True, text=True, timeout=30)
    report("SIGTERM: 转成 KeyboardInterrupt", "CAUGHT" in r.stdout, r.stdout.strip()[-40:])


def main():
    case_takeover_free()
    case_takeover_idle_webapp()
    case_refuse()
    case_restore_after_kill()
    case_newcomer()
    case_holder_gone()
    case_other_res()
    case_depth_always_on()
    case_stone()
    case_sigterm()
    bad = [n for n, ok in RESULTS if not ok]
    print(f"\n{len(RESULTS) - len(bad)}/{len(RESULTS)} 通过"
          + (f";失败: {bad}" if bad else ""))
    shutil.rmtree(TMP, ignore_errors=True)
    sys.exit(1 if bad else 0)


if __name__ == "__main__":
    main()
