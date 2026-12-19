"""01–06 无硬件回归。保留 SDK 的参数检查和指令编码，替换串口、相机、时钟与按键。"""
import csv
import os
from pathlib import Path
import struct
import sys
import tempfile
import time
from unittest.mock import patch
from contextlib import ExitStack

import cv2
import numpy as np
import serial
from pymycobot import MyCobot280
from pymycobot.common import ProtocolCode as P

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(Path(__file__).resolve().parent))
import launcher


class Clock:
    now = 1000.0

    def sleep(self, seconds):
        self.now += seconds

    def tick(self):
        self.now += .02
        if self.now > 2000:
            raise TimeoutError("模拟程序未能退出")
        return self.now


class VirtualBoard:
    """仅响应本项目用到的指令。定位是理想回读，不模拟逆解或碰撞。"""
    def __init__(self):
        self.angles = [0.] * 6
        self.coords = [45., -63., 420., -90., 0., -90.]
        self.paused, self.mode, self.claw = 0, 1, 50
        self.history = []
        self.position = 1

    def reply(self, frame, has_reply, code):
        assert frame[:2] == [254, 254] and frame[3] == code and frame[-1] == 250
        args = frame[4:-1]
        self.history.append((code, args))
        if code == P.SEND_ANGLE:
            self.angles[args[0]-1] = int.from_bytes(args[1:3], "big", signed=True)/100
        elif code in (P.SEND_ANGLES, P.SEND_COORDS):
            vals = struct.unpack(">6h", bytes(args[:12]))
            if code == P.SEND_ANGLES:
                self.angles = [v/100 for v in vals]
                if self.angles == [0]*6:
                    self.coords = [45., -63., 420., -90., 0., -90.]
            else:
                self.coords = [v/(10 if i < 3 else 100) for i,v in enumerate(vals)]
        elif code in (P.PAUSE, P.STOP):
            # 覆盖停止后暂停标志仍为 1 的控制器，防止启动检查重复触发。
            self.paused = 1
        elif code == P.RESUME:
            self.paused = 0
        elif code == P.SET_FRESH_MODE:
            self.mode = args[0]
        elif code == P.SET_GRIPPER_VALUE:
            self.claw = args[0]
        elif code == P.SET_GRIPPER_STATE:
            self.claw = 100 if args[0] == 0 else 0
        elif code not in (P.CLEAR_ERROR_INFO, P.SET_COLOR):
            return {P.GET_ANGLES: list(self.angles), P.GET_COORDS: list(self.coords),
                    P.GET_ANGLES_PLAN: list(self.angles), P.GET_COORDS_PLAN: list(self.coords),
                    P.GET_ERROR_INFO: 0, P.IS_MOVING: 0, P.IS_IN_POSITION: self.position,
                    P.IS_ALL_SERVO_ENABLE: 1, P.IS_FREE_MODE: 0,
                    P.GET_JOINT_MAX_ANGLE: 140, P.GET_JOINT_MIN_ANGLE: -140,
                    P.IS_PAUSED: self.paused, P.GET_FRESH_MODE: self.mode,
                    P.GET_GRIPPER_VALUE: self.claw, P.IS_POWER_ON: 1}[code]
        return 1


class FakeCamera:
    def __init__(self, *args):
        self.opened = True

    def isOpened(self):
        return self.opened

    def set(self, *args):
        return True

    def get(self, prop):
        return {3:640, 4:480, 5:30}.get(prop,0)

    def read(self):
        return self.opened, np.full((480,640,3), 120, np.uint8)

    def release(self):
        self.opened = False


def interactive():
    """在模拟进程内替换物理接口，保留 GUI 的鼠标和键盘输入。"""
    from unittest.mock import MagicMock
    board = VirtualBoard()
    serial.Serial = MagicMock(return_value=MagicMock(is_open=True, baudrate=115200))
    MyCobot280._res = board.reply
    MyCobot280._write = lambda *args: sys.exit("模拟进程禁止真实写入")

    class Grid(FakeCamera):
        def read(self):
            time.sleep(.03)
            frame = np.full((480,640,3), (57,40,22), np.uint8)
            for x in range(0,640,40):
                cv2.line(frame,(x,0),(x,480),(82,63,40))
            for y in range(0,480,40):
                cv2.line(frame,(0,y),(640,y),(82,63,40))
            cv2.drawMarker(frame,(320,240),(165,215,200),cv2.MARKER_CROSS,42,2)
            cv2.putText(frame,"SIMULATION   /   NO CAMERA",(18,444),
                        cv2.FONT_HERSHEY_SIMPLEX,.63,(195,238,213),1,cv2.LINE_AA)
            return True,frame
    cv2.VideoCapture = Grid


def run(key, folder, emit=None):
    """实际执行入口 main，在临时目录校验输出。"""
    _, group, name, _ = launcher.TASKS[key]
    path = launcher.script_path(group, name)
    clock, board = Clock(), VirtualBoard()
    with ExitStack() as ctx:
        def replace(obj, attr, value):
            ctx.enter_context(patch.object(obj, attr, value))
        ctx.enter_context(patch.dict(os.environ, MYCOBOT_PORT="SIMULATED", MYCOBOT_CAM="0"))
        replace(sys, "path", [str(path.parent), *sys.path])
        replace(sys, "argv", [str(path)])
        replace(sys.stdin, "isatty", lambda: True)
        port = ctx.enter_context(patch("serial.Serial", autospec=True)).return_value
        port.is_open, port.baudrate = True, 115200
        def reply(frame, has_reply, code):
            result = board.reply(frame, has_reply, code)
            if emit and code in (P.GET_ANGLES, P.SEND_ANGLE, P.SEND_ANGLES):
                emit("angles", list(board.angles))
            if emit and code in (P.GET_COORDS, P.SEND_COORDS):
                emit("coords", list(board.coords))
            return result
        replace(MyCobot280, "_res", staticmethod(reply))
        replace(MyCobot280, "_write", lambda *a: sys.exit("禁止真实写入"))
        replace(cv2, "VideoCapture", FakeCamera)
        for op in ("namedWindow", "resizeWindow", "imshow", "destroyAllWindows"):
            replace(cv2, op, lambda *a: None)
        replace(time, "sleep", clock.sleep)
        replace(time, "time", clock.tick)
        replace(time, "monotonic", clock.tick)
        task = __import__(name)
        if key == "2":
            replace(task, "OUT_PATH", str(folder/"相机.jpg"))
        if key == "7":
            keys = iter("qapx?")
            def read(*a, **kw):
                clock.sleep(.2)
                k = next(keys, None)
                if k is None:
                    raise KeyboardInterrupt
                return k
            replace(task.RawKeyboard, "__enter__", lambda self: self)
            replace(task.RawKeyboard, "read", read)
        if key == "12":
            sys.argv += ["--out-dir", str(folder)]
            keys = iter("yhc?p")
            def wait(t):
                if sys._getframe(1).f_code.co_name != "main":
                    return -1
                clock.sleep(.2)
                k = next(keys, None)
                if k is None:
                    raise KeyboardInterrupt
                return ord(k)
            replace(cv2, "waitKey", wait)
        assert task.main() in (None, 0)
        sent = [cmd for cmd, _ in board.history]
        if key == "2":
            assert (folder/"相机.jpg").stat().st_size > 0
        elif key == "11":
            assert [a[0] for c,a in board.history if c==P.SET_GRIPPER_VALUE] == list(range(0,101,10))
            assert [a[0] for c,a in board.history if c==P.SET_GRIPPER_STATE] == [0,1]
            board.claw=255
            board.history.clear()
            try:
                task.main()
            except SystemExit as e:
                assert "255" in str(e)
            else:
                raise AssertionError("未拒绝脱机夹爪")
            assert all(c==P.GET_GRIPPER_VALUE for c,_ in board.history)
        elif key == "12":
            assert (folder/"000.jpg").stat().st_size > 0
            with (folder/"jog_capture.csv").open(encoding="utf-8-sig") as f:
                rows=list(csv.reader(f))
            assert len(rows)==2 and len(rows[1])==14 and all(rows[1])
            assert sent.count(P.SEND_ANGLES)==2
        elif key in ("9","10"):
            startup = sent[:sent.index(P.SEND_ANGLES)]
            assert not {P.STOP,P.PAUSE,P.RESUME}.intersection(startup)
            assert board.paused==0 and P.PAUSE in sent and P.RESUME in sent
            board.paused=1
            board.history.clear()
            try:
                task.prepare_segments(MyCobot280("SIMULATED",115200))
            except RuntimeError as exc:
                assert "暂停" in str(exc)
            else:
                raise AssertionError("真实暂停未被拦截")
            assert all(c not in (P.RESUME,P.SEND_ANGLES,P.STOP) for c,_ in board.history)
            board.paused=0
            if key=="10":
                assert sent.count(P.SET_COLOR)>=2
            for code in (-1,0):
                board.position=code
                board.history.clear()
                try:
                    task.run_segments(MyCobot280("SIMULATED",115200),[0]*6,.1,.1,.3)
                except (RuntimeError,TimeoutError):
                    assert board.history[-1][0]==P.STOP
                else:
                    raise AssertionError("异常状态被误判为到位")
        elif key in ("3", "4", "5", "6", "8"):
            first_move = min(sent.index(c) for c in (P.SEND_ANGLE, P.SEND_ANGLES, P.SEND_COORDS) if c in sent)
            assert not {P.STOP, P.PAUSE, P.RESUME}.intersection(sent[:first_move])
            if key == "6":
                assert sent.count(P.SEND_COORDS) == 2
            elif key == "8":
                assert board.mode == 1 and P.SEND_COORDS in sent
        elif key=="7":
            assert sent.count(P.SEND_ANGLES)==3
        print(f"[PASS] {group} {name}   {len(sent)} 条模拟指令", flush=True)


def test_demo_arrival():
    """用实机回读和边界工况回放验证 demo_arrival 的到位判定。"""
    if str(ROOT) not in sys.path:
        sys.path.append(str(ROOT))
    import demo_arrival

    class ReplayBot:
        def __init__(self, frames):
            self.frames = list(frames)
            self.index = 0
            self.stops = 0

        def _cur(self):
            return self.frames[min(self.index, len(self.frames) - 1)]

        def is_in_position(self, target, mode):
            return self._cur().get("flag", 0)

        def get_coords(self):
            return self._cur().get("pose")

        def get_angles(self):
            return self._cur().get("pose")

        def is_power_on(self):
            return self._cur().get("power", 1)

        def is_paused(self):
            return self._cur().get("paused", 0)

        def is_moving(self):
            return self._cur().get("moving", 0)

        def get_error_information(self):
            val = self._cur().get("error", 0)
            self.index += 1
            return val

        def stop(self):
            self.stops += 1
            return 1

    clock = Clock()
    with patch.object(demo_arrival.time, "sleep", clock.sleep), \
            patch.object(demo_arrival.time, "monotonic", clock.tick):
        # 1) 回放 03 实机 Z -30 mm 超时现场（flag=0，实测偏差 1.44 mm / 1.23°）
        target = [44.6, -63.3, 391.2, -89.47, -0.78, -89.91]
        real_pose = [44.0, -63.2, 389.9, -90.7, -1.39, -89.8]
        bot = ReplayBot([
            {"moving": 1, "flag": 0, "pose": [44.6, -63.3, 410.0, -89.5, -0.8, -89.9]},
            {"moving": 1, "flag": 0, "pose": [44.2, -63.2, 396.0, -90.1, -1.1, -89.8]},
            {"moving": 0, "flag": 0, "pose": real_pose},
            {"moving": 0, "flag": 0, "pose": real_pose},
            {"moving": 0, "flag": 0, "pose": real_pose},
        ])
        assert demo_arrival.wait_arrival(bot, target, coords=True, timeout=5) == real_pose
        assert bot.stops == 0 and bot.index == 5

        # 2) 回放 02 归零附近返程（奇异位附近实测稳态偏差约 2.98 mm）
        start_zero = [44.6, -63.2, 421.0, -89.73, -0.79, -89.82]
        end_zero = [47.5, -63.1, 420.3, -90.7, -0.78, -89.72]
        bot = ReplayBot([{"moving": 0, "flag": 0, "pose": end_zero}] * 3)
        assert demo_arrival.wait_arrival(bot, start_zero, coords=True, timeout=5) == end_zero
        assert bot.stops == 0

        # 3) ±180° 姿态角跨界与慢速漂移防误放行
        wrap_target = [100.0, 0.0, 300.0, 179.5, 0.0, -179.5]
        settled = [100.2, -0.3, 300.1, -179.8, 0.4, 179.7]
        bot = ReplayBot([
            {"moving": 0, "flag": 0, "pose": [100.2, -0.3, 301.5, -179.8, 0.4, 179.7]},
            {"moving": 0, "flag": 0, "pose": [100.2, -0.3, 300.8, -179.8, 0.4, 179.7]},
            {"moving": 0, "flag": 0, "pose": settled},
            {"moving": 0, "flag": 0, "pose": settled},
            {"moving": 0, "flag": 0, "pose": settled},
        ])
        assert demo_arrival.wait_arrival(bot, wrap_target, coords=True, timeout=5) == settled
        assert bot.stops == 0 and bot.index == 5

        # 4) 明显偏离目标必须超时并停止
        bot = ReplayBot([{"moving": 0, "flag": 0, "pose": [44.6, -63.3, 410.0, -89.47, -0.78, -89.91]}])
        try:
            demo_arrival.wait_arrival(bot, target, coords=True, timeout=1.0)
        except TimeoutError:
            assert bot.stops == 1
        else:
            raise AssertionError("大幅偏差未被拦截")

        # 5) 关节归零：离零位还有 25.8°（实机旧日志）或 flag=0 都不能放行
        for bad_frame in (
            {"moving": 0, "flag": 1, "pose": [0.0, 0.43, -25.83, -0.17, 0.35, 24.08]},
            {"moving": 0, "flag": 0, "pose": [0.1, 0.0, -0.2, 0.2, 0.1, -0.5]},
        ):
            bot = ReplayBot([bad_frame])
            try:
                demo_arrival.wait_arrival(bot, [0] * 6, coords=False, timeout=1.0)
            except TimeoutError:
                assert bot.stops == 1
            else:
                raise AssertionError("未到位关节被误判为完成")

        # 6) 单次瞬时串口抖动可恢复；连续 3 次失败必须停止；故障/暂停必须立即停止
        bot = ReplayBot([
            {"moving": 0, "flag": 0, "pose": -1},
            {"moving": 0, "flag": 0, "pose": real_pose},
            {"moving": 0, "flag": 0, "pose": real_pose},
            {"moving": 0, "flag": 0, "pose": real_pose},
        ])
        assert demo_arrival.wait_arrival(bot, target, coords=True, timeout=5) == real_pose
        assert bot.stops == 0

        bot = ReplayBot([{"moving": 0, "flag": -1, "pose": -1}] * 4)
        try:
            demo_arrival.wait_arrival(bot, target, coords=True, timeout=5)
        except RuntimeError as exc:
            assert "连续 3 次" in str(exc) and bot.stops == 1 and bot.index == 3
        else:
            raise AssertionError("连续通信失败未被拦截")

        for fault in ({"paused": 1}, {"error": 32}, {"power": 0}):
            bot = ReplayBot([{"moving": 0, "flag": 1, "pose": real_pose, **fault}])
            try:
                demo_arrival.wait_arrival(bot, target, coords=True, timeout=5)
            except RuntimeError as exc:
                assert "状态异常" in str(exc) and bot.stops == 1 and bot.index == 1
            else:
                raise AssertionError(f"控制器异常 {fault} 未立即停止")

    print("[PASS] demo_arrival 实机回放与边界测试", flush=True)


if __name__ == "__main__":
    if not sys.argv[1:]:
        test_demo_arrival()
    with tempfile.TemporaryDirectory(prefix="模拟 ") as tmp:
        for key in sys.argv[1:] or map(str, range(1,13)):
            run(key, Path(tmp))

