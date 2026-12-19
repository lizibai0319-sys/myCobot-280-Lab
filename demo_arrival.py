"""01–03 非抓取演示的到位检查。只读回报，失败后停止，不重发目标。"""
import math
import time

COORD_POS_TOL_MM = 5.0
COORD_ANG_TOL_DEG = 3.0
JOINT_ANG_TOL_DEG = 2.0
STABLE_SAMPLES = 3
STABLE_POS_DELTA_MM = 0.5
STABLE_ANG_DELTA_DEG = 0.5
MAX_READ_RETRIES = 3
STALL_TIMEOUT_SEC = 4.0


def _ack_timeouts():
    from pymycobot.common import ProtocolCode as P
    return {
        P.SEND_ANGLE: 0.6,
        P.SEND_ANGLES: 0.6,
        P.SEND_COORD: 0.6,
        P.SEND_COORDS: 0.6,
        P.SET_GRIPPER_STATE: 0.6,
        P.SET_GRIPPER_VALUE: 0.6,
        P.STOP: 0.8,
        P.PAUSE: 0.8,
        P.RESUME: 0.8,
        P.SET_FRESH_MODE: 0.6,
        P.GET_ANGLES: 0.3,
        P.GET_COORDS: 0.3,
        P.GET_ANGLES_PLAN: 0.3,
        P.GET_COORDS_PLAN: 0.3,
        P.IS_POWER_ON: 0.3,
        P.IS_PAUSED: 0.3,
        P.IS_MOVING: 0.3,
        P.GET_ERROR_INFO: 0.3,
        P.GET_FRESH_MODE: 0.3,
        P.IS_ALL_SERVO_ENABLE: 0.3,
        P.IS_FREE_MODE: 0.3,
        P.GET_GRIPPER_VALUE: 0.3,
    }


def enable_serial_timeouts(mc):
    """Windows 下 pymycobot 4.0.8 默认仅等 0.15s；仅对真实串口读取放宽超时。"""
    try:
        from pymycobot.common import read as sdk_read
    except Exception:
        return
    cls_read = getattr(type(mc), "_read", None)
    if cls_read is not sdk_read or hasattr(mc, "_timeout_wrapped"):
        return
    timeouts = _ack_timeouts()

    def _read_with_timeout(genre, *args, **kwargs):
        if "timeout" not in kwargs and genre in timeouts:
            kwargs["timeout"] = timeouts[genre]
        return sdk_read(mc, genre, *args, **kwargs)

    mc._read = _read_with_timeout
    mc._timeout_wrapped = True


def stop_robot(mc, retries=3, delay=0.15):
    """安全停止支持重试；若控制器应答 1，记录标志以避免重复 stop。"""
    last = None
    for attempt in range(max(1, retries)):
        try:
            ack = mc.stop()
            if ack == 1:
                try:
                    mc._stop_confirmed = True
                except Exception:
                    pass
                return 1
            last = f"应答 {ack}"
        except Exception as exc:
            last = str(exc)
        if attempt + 1 < retries:
            time.sleep(delay)
    print(f"[警告] 停止未确认（已尝试 {retries} 次：{last}），请远离运动范围并在必要时断电", flush=True)
    return -1


def validate_pose(values):
    if (not isinstance(values, (list, tuple)) or len(values) != 6 or
            not all(type(x) in (int, float) and math.isfinite(x) for x in values)):
        raise RuntimeError(f"位姿数据无效 {values}")
    return list(values)


def _read_state(mc):
    power, paused = mc.is_power_on(), mc.is_paused()
    moving, error = mc.is_moving(), mc.get_error_information()
    if power == 0 or paused == 1 or (type(error) is int and error > 0):
        raise RuntimeError(f"状态异常，上电 {power}，暂停 {paused}，运动 {moving}，错误码 {error}")
    if power != 1 or paused != 0 or moving not in (0, 1) or error != 0:
        return None, f"通信回读异常，上电 {power}，暂停 {paused}，运动 {moving}，错误码 {error}"
    return moving, None


def check_state(mc, retries=2):
    """真实故障立即抛出；仅在通信回读 -1 等瞬时异常时有限重试。"""
    issue = "未知异常"
    for attempt in range(max(1, retries)):
        moving, issue = _read_state(mc)
        if issue is None:
            return moving
        if attempt + 1 < retries:
            time.sleep(0.12)
    raise RuntimeError(issue)


def _safe_query(fn):
    try:
        return fn()
    except Exception as exc:
        return f"异常({exc})"


def check_servos(mc):
    servo = _safe_query(mc.is_all_servo_enable)
    free = _safe_query(mc.is_free_mode)
    if servo == 0:
        raise RuntimeError("六轴未全部使能（is_all_servo_enable=0），无法运动")
    if free == 1:
        raise RuntimeError("控制器处于拖动模式（is_free_mode=1），无法运动")
    return servo, free


def prepare_demo(mc):
    """统一使用插补模式 0（与 08–11 一致），避免各脚本在 0/1 之间反复切换。"""
    enable_serial_timeouts(mc)
    if check_state(mc):
        raise RuntimeError("机械臂仍在运动，未启动演示")
    servo, free = check_servos(mc)
    mode = mc.get_fresh_mode()
    if mode != 0:
        ack = mc.set_fresh_mode(0)
        if ack not in (1, None):
            raise RuntimeError(f"切换插补模式失败，应答 {ack}")
        time.sleep(.35)
        mode = mc.get_fresh_mode()
    if mode != 0 or check_state(mc):
        raise RuntimeError(f"无法确认插补模式（当前 {mode}）或静止状态，请断电重启控制器后重试")
    print(f"[准备] 上电 1  暂停 0  运动 0  错误码 0  刷新模式 {mode}  六轴使能 {servo}  拖动 {free}", flush=True)


def send_checked(mc, label, target, send_fn, *args, coords=False):
    """发指令前核实状态并记录起点；发指令后必须检查应答，绝不静默吞掉 -1。"""
    enable_serial_timeouts(mc)
    if check_state(mc):
        raise RuntimeError(f"[{label}] 机械臂仍在运动，未发送目标")
    check_servos(mc)
    initial_raw = mc.get_coords() if coords else mc.get_angles()
    initial = validate_pose(initial_raw)
    ack = send_fn(*args)
    if ack != 1:
        raise RuntimeError(
            f"[{label}] 指令未获确认（应答 {ack}），目标 {target}，"
            f"刷新模式 {_safe_query(mc.get_fresh_mode)}，禁止重发")
    print(f"[{label}] 控制器已应答（1），目标 {target}，等待实测到位", flush=True)
    return initial


def difference(a, b, coords):
    if not coords:
        return 0., max(abs(x - y) for x, y in zip(a, b))
    return (math.dist(a[:3], b[:3]),
            max(abs((x - y + 180) % 360 - 180) for x, y in zip(a[3:], b[3:])))


def _log_stall_diag(mc, coords):
    plan = _safe_query(mc.get_coords_plan if coords else mc.get_angles_plan)
    mode = _safe_query(mc.get_fresh_mode)
    servo = _safe_query(mc.is_all_servo_enable)
    free = _safe_query(mc.is_free_mode)
    print(f"[诊断] 规划值 {plan}  刷新模式 {mode}  六轴使能 {servo}  拖动 {free}", flush=True)


def wait_arrival(mc, target, coords=False, timeout=20, pos_tol=None, ang_tol=None,
                 initial=None, stall_timeout=STALL_TIMEOUT_SEC):
    """坐标允许小幅稳态偏差并要求连续停稳；关节同时要求固件确认到位。"""
    if pos_tol is None:
        pos_tol = COORD_POS_TOL_MM if coords else 0.0
    if ang_tol is None:
        ang_tol = COORD_ANG_TOL_DEG if coords else JOINT_ANG_TOL_DEG
    try:
        target = validate_pose(target)
        start = time.monotonic()
        deadline = start + timeout
        stable = []
        last = "尚无回读"
        next_log = 0
        bad_reads = 0
        first_read = True
        displaced = False
        diag_logged = False
        check_stall = False
        if initial is not None:
            initial = validate_pose(initial)
            req_pos, req_ang = difference(initial, target, coords)
            check_stall = (req_pos > 2.0) if coords else (req_ang > 2.0)
        while time.monotonic() < deadline:
            time.sleep(.25 if first_read else .20)
            first_read = False
            flag = mc.is_in_position(target, int(coords))
            raw = mc.get_coords() if coords else mc.get_angles()
            moving, comm_issue = _read_state(mc)
            pose_ok = (isinstance(raw, (list, tuple)) and len(raw) == 6 and
                       all(type(x) in (int, float) and math.isfinite(x) for x in raw))
            if flag not in (0, 1) or not pose_ok or comm_issue is not None:
                stable.clear()
                bad_reads += 1
                reason = comm_issue or (
                    f"到位查询返回 {flag}" if flag not in (0, 1) else f"位姿数据无效 {raw}")
                if bad_reads >= MAX_READ_RETRIES:
                    raise RuntimeError(f"连续 {bad_reads} 次通信回读失败：{reason}")
                last = f"回读重试 {bad_reads}/{MAX_READ_RETRIES}（{reason}）"
                continue
            bad_reads = 0
            actual = list(raw)
            if initial is not None:
                dp, da = difference(actual, initial, coords)
                if dp > 0.5 or da > 0.5:
                    displaced = True
            pos, ang = difference(actual, target, coords)
            last = (f"运动 {moving}，到位标志 {flag}，"
                    + (f"位置偏差 {pos:.2f} mm，" if coords else "")
                    + f"最大角度偏差 {ang:.2f}°，回读 {actual}")
            now = time.monotonic()
            if now >= next_log:
                print("[等待] " + last, flush=True)
                next_log = now + 2
            if moving or (coords and pos > pos_tol) or ang > ang_tol or (not coords and flag != 1):
                stable.clear()
                if check_stall and not displaced and moving == 0:
                    elapsed = now - start
                    if elapsed >= 1.0 and not diag_logged:
                        _log_stall_diag(mc, coords)
                        diag_logged = True
                    if elapsed >= stall_timeout:
                        _log_stall_diag(mc, coords)
                        raise RuntimeError(
                            f"指令已发出 {elapsed:.1f} 秒但机械臂完全未动（运动 0），提前停止。"
                            f"{last}，目标 {target}。若电源与使能正常，请断电重启机械臂（等待 5–10 秒至 Atom:ok）后再试。")
                continue
            # 连续采样之间也要稳定，避免慢速经过容差区时提前放行。
            if any(dp > STABLE_POS_DELTA_MM or da > STABLE_ANG_DELTA_DEG for dp, da in
                   (difference(actual, previous, coords) for previous in stable)):
                stable.clear()
            stable.append(actual)
            if len(stable) >= STABLE_SAMPLES:
                print("[连续三次停稳] " + last, flush=True)
                return actual
        raise TimeoutError(f"{timeout} 秒内未确认到位，停止后续动作。{last}，目标 {target}")
    except BaseException:
        stop_robot(mc)
        raise
