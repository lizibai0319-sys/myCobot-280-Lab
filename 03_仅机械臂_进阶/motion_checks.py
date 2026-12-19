"""03 共用到位检查。只有调用方显式发出动作时才访问机械臂。"""
from pathlib import Path
import sys
import time

_ROOT = str(Path(__file__).resolve().parents[1])
if _ROOT not in sys.path:
    sys.path.append(_ROOT)
from demo_arrival import check_servos, enable_serial_timeouts, stop_robot


def prepare_segments(mc):
    """启动前核实状态。静止时不重复发 stop，也不恢复未知的旧动作。"""
    enable_serial_timeouts(mc)

    def check():
        state = (mc.is_power_on(), mc.is_moving(), mc.is_paused(), mc.get_error_information())
        print("[启动检查] 上电 %s  运动 %s  暂停 %s  错误码 %s" % state, flush=True)
        if state == (1, 0, 1, 0):
            raise RuntimeError("控制器已暂停，请清场后使用「解除暂停」。")
        if state != (1, 0, 0, 0):
            raise RuntimeError(f"启动检查失败，状态 {state}。请检查设备和通信。")

    check()
    check_servos(mc)
    mode = mc.get_fresh_mode()
    if mode == 0:
        ack = mc.set_fresh_mode(1)
        if ack not in (1, None):
            raise RuntimeError(f"切换刷新模式失败，应答 {ack}。")
        time.sleep(.35)
        mode = mc.get_fresh_mode()
    if mode != 1:
        raise RuntimeError(f"刷新模式回读异常（{mode}），未启动运动。")
    check()


def check_position(mc, target, mode=0):
    """检查目标与错误码，区分运动中、已到位和通信失败。"""
    state = mc.is_in_position(target, mode)
    err = mc.get_error_information()
    if state not in (0, 1) or err != 0:
        raise RuntimeError(f"到位查询异常，状态 {state}，错误码 {err}")
    return state == 1


def require_position(mc, target, mode=0, timeout=3):
    """SDK 4.0.8 的同步接口在超时时也返回 1，需单独检查到位和停稳。"""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if check_position(mc, target, mode) and mc.is_moving() == 0:
            return
        time.sleep(0.1)
    raise TimeoutError(f"未确认到位，取消后续动作。目标 {target}")


def run_segments(mc, target, run_sec, pause_sec, timeout):
    """分段接近目标，成功时取消残留暂停。中断或失败时只停止，不恢复运动。"""
    deadline = time.monotonic() + timeout
    print(f"→ 以速度 10 分段前往 {target}，观察各关节间歇转动。", flush=True)
    try:
        if mc.send_angles(target, 10) != 1:
            raise RuntimeError(f"发送分段目标未获确认，目标 {target}")
        while time.monotonic() < deadline:
            time.sleep(run_sec)
            if mc.pause() != 1:
                raise RuntimeError("分段暂停指令未获确认，取消后续动作。")
            time.sleep(pause_sec)
            if check_position(mc, target):
                # 实机到位仍可保持 paused=1。先停止并核实静止，再解除暂停。
                stop_robot(mc)
                time.sleep(0.35)
                require_position(mc, target)
                paused = mc.is_paused()
                if paused == 1:
                    if mc.resume() != 1:
                        raise RuntimeError("解除暂停指令未获确认，取消后续动作。")
                    time.sleep(0.35)
                if paused not in (0, 1) or mc.is_paused() != 0:
                    raise RuntimeError("控制器暂停状态异常，取消后续动作。")
                require_position(mc, target)
                return True
            if time.monotonic() < deadline:
                if mc.resume() != 1:
                    raise RuntimeError("恢复分段运动指令未获确认，取消后续动作。")
        raise TimeoutError("分段运动超时，已取消后续动作。")
    except BaseException:
        stop_robot(mc)
        raise

