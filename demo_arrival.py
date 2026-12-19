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


def check_state(mc):
    moving, issue = _read_state(mc)
    if issue is not None:
        raise RuntimeError(issue)
    return moving


def prepare_demo(mc):
    if check_state(mc):
        raise RuntimeError("机械臂仍在运动，未启动演示")
    mode = mc.get_fresh_mode()
    if mode == 0:
        mc.set_fresh_mode(1)
        time.sleep(.35)
        mode = mc.get_fresh_mode()
    if mode != 1 or check_state(mc):
        raise RuntimeError("无法确认刷新模式或静止状态")


def difference(a, b, coords):
    if not coords:
        return 0., max(abs(x - y) for x, y in zip(a, b))
    return (math.dist(a[:3], b[:3]),
            max(abs((x - y + 180) % 360 - 180) for x, y in zip(a[3:], b[3:])))


def wait_arrival(mc, target, coords=False, timeout=20, pos_tol=None, ang_tol=None):
    """坐标允许小幅稳态偏差并要求连续停稳；关节同时要求固件确认到位。"""
    if pos_tol is None:
        pos_tol = COORD_POS_TOL_MM if coords else 0.0
    if ang_tol is None:
        ang_tol = COORD_ANG_TOL_DEG if coords else JOINT_ANG_TOL_DEG
    try:
        target = validate_pose(target)
        deadline = time.monotonic() + timeout
        stable = []
        last = "尚无回读"
        next_log = 0
        bad_reads = 0
        while time.monotonic() < deadline:
            time.sleep(.14)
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
        try:
            mc.stop()
        except Exception:
            pass
        raise
