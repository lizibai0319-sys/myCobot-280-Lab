"""Shared serial boundary for the bundled pymycobot 4.0.8. No camera or GUI imports."""
from contextlib import contextmanager
import math
from functools import wraps
import os

BAUD = 115200
DEFAULT_PORT = os.environ.get("MYCOBOT_PORT", "/dev/ttyACM0")


def log(message):
    print(message, flush=True)


def connect_robot(port, baud):
    # The SDK uses the concrete class name for model-specific limits.
    from pymycobot import MyCobot280 as SDK
    from pymycobot.common import ProtocolCode as P

    class MyCobot280(SDK):
        """Keep the SDK encoder, validation, GUI events and lock. Never replay a target."""

        def _res(self, real_command, has_reply, genre):
            if genre not in (P.SEND_ANGLES, P.SEND_COORDS, P.SET_GRIPPER_STATE):
                return super()._res(real_command, has_reply, genre)
            # _mesg holds the SDK lock here. SDK._res would retry up to three times.
            # Recheck cancellation inside the lock in case STOP overtook this request.
            if hasattr(self, "check_cancelled"):
                self.check_cancelled()
            self._serial_port.reset_input_buffer()
            self._write(self._flatten(real_command))
            log(f"[串口] 已写入 0x{genre:02X}，等待控制器应答")
            data = self._read(genre)
            if not data or bytes(data) != bytes((0xFE, 0xFE, 3, genre, 1, 0xFA)):
                raise RuntimeError(f"未收到成功应答，执行状态未知，禁止重发。回包 {data!r}")
            return 1

    return MyCobot280(port, baud)


@contextmanager
def session(args):
    """One connection per task. Read-only checks never stop, resume or clear errors."""
    log(f"[串口连接] {args.port} @ {args.baud}")
    mc = connect_robot(args.port, args.baud)
    try:
        yield mc
    except BaseException:
        if args.cmd != "inspect":
            try:
                if mc.stop() != 1:
                    raise RuntimeError("未收到停止确认")
                log("[停止] 控制器已应答，已取消后续动作")
            except Exception as exc:
                log(f"[警告] 停止未确认，请立即检查现场并在必要时断电。{exc}")
        raise
    finally:
        mc.close()


def vector(values, label):
    if (not isinstance(values, (list, tuple)) or len(values) != 6 or
            not all(type(v) in (int, float) and math.isfinite(v) for v in values)):
        raise RuntimeError(f"{label}无效：{values}")
    return list(values)


def read_coords(mc):
    return vector(mc.get_coords(), "实测位姿")


def motion_state(mc):
    power, paused = mc.is_power_on(), mc.is_paused()
    moving, error = mc.is_moving(), mc.get_error_information()
    if power != 1 or paused != 0 or moving not in (0, 1) or error != 0:
        raise RuntimeError(f"上电 {power}，暂停 {paused}，运动 {moving}，错误码 {error}。请检查控制器")
    return moving


def check_ready(mc):
    if motion_state(mc):
        raise RuntimeError("机械臂仍在运动，未发送新目标")
    if mc.is_all_servo_enable() != 1 or mc.is_free_mode() != 0:
        raise RuntimeError("请检查六轴使能和拖动模式")
    if mc.get_end_type() != 0 or mc.get_reference_frame() != 0:
        raise RuntimeError("需要基座坐标系和法兰末端，请检查控制器设置")


def prepare_robot(mc):
    check_ready(mc)
    mode = mc.get_fresh_mode()
    if mode == 1:
        mc.set_fresh_mode(0)
        mode = mc.get_fresh_mode()
    if mode != 0:
        raise RuntimeError(f"无法确认插补模式，回读 {mode}，未发送目标")
    log("[控制器] 已确认上电、静止、六轴使能、插补模式 0")


def report(mc):
    """Include the controller plan separately from the actual measured pose."""
    log(f"[诊断] 上电 {mc.is_power_on()}，暂停 {mc.is_paused()}，运动 {mc.is_moving()}，"
        f"错误码 {mc.get_error_information()}，刷新模式 {mc.get_fresh_mode()}")
    log(f"[诊断] 六轴使能 {mc.is_all_servo_enable()}，拖动 {mc.is_free_mode()}，"
        f"参考系 {mc.get_reference_frame()}，末端类型 {mc.get_end_type()}")
    log(f"[实测] 关节 {vector(mc.get_angles(), '实测关节')}，末端 {read_coords(mc)}")
    log(f"[规划] 关节 {mc.get_angles_plan()}，末端 {mc.get_coords_plan()}")

def controlled(function):
    """Own one connection for a physical command. Never connect for the 08 camera-only probe."""
    @wraps(function)
    def execute(args):
        try:
            if args.cmd == "probe" and getattr(args, "move", True) is False:
                return function(args, None)
            if not all(math.isfinite(v) for v in vars(args).values() if isinstance(v, float)):
                raise ValueError("参数必须是有限数值")
            with session(args) as mc:
                result = function(args, mc)
                if result:
                    raise RuntimeError("本次任务已取消或未完成")
                return 0
        except KeyboardInterrupt:
            log("[中断] 已取消后续动作")
            return 130
        except Exception as exc:
            log(f"[错误] {exc}")
            return 1
    return execute
