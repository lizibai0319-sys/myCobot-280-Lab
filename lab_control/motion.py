"""Pose planning and arrival checks for experiments 08 through 11."""
import math
import time

from .robot_link import check_ready, log, motion_state, read_coords, vector


def pose_error(actual, target):
    mm = math.dist(actual[:3], target[:3])
    deg = max(abs((a - b + 180) % 360 - 180) for a, b in zip(actual[3:], target[3:]))
    return mm, deg


def observation_angles(mc, target):
    """Use current angles as the seed. Never substitute a cached robot-specific joint pose."""
    current = vector(mc.get_angles(), "当前关节角")
    started = time.monotonic()
    angles = vector(mc.solve_inv_kinematics(target, current), "关节逆解")
    log(f"[关节逆解] {time.monotonic()-started:.3f}s，六轴 {angles}")
    for i, angle in enumerate(angles, 1):
        lo, hi = mc.get_joint_min_angle(i), mc.get_joint_max_angle(i)
        if not (type(lo) in (int, float) and type(hi) in (int, float) and
                -180 <= lo < 0 < hi <= 180 and lo <= angle <= hi):
            raise RuntimeError(f"J{i} 目标 {angle}° 或限位 [{lo}, {hi}] 无效")
    predicted = vector(mc.angles_to_coords(angles), "关节正解")
    pos, ang = pose_error(predicted, target)
    if pos > 1.0 or ang > 1.0:
        raise RuntimeError(f"关节正解不匹配：{predicted}，未发送目标")
    log(f"[关节正解] {predicted}，请核对实际运动范围")
    return angles


def verify_observation(mc, target):
    check_ready(mc)
    actual = read_coords(mc)
    pos, ang = pose_error(actual, target)
    if pos > 5.0 or ang > 3.0:
        raise RuntimeError("观察位已变化，请重新确认设备")
    return actual


def wait_arrival(mc, target, initial, joints, sent, deadline, settle, pos_tol, ang_tol, label, horizontal=False):
    started = time.monotonic()
    next_log = started
    displaced = False
    missed = False
    plan_logged = False
    first_read = True
    required_mm, required_deg = pose_error(initial, target)
    require_motion = sent and (required_mm > 0.5 or required_deg > 0.5)
    stable = []
    last = f"初始位姿 {initial}"
    while time.monotonic() < deadline:
        # Give the controller time to start before polling. An SDK -1 is not a pose.
        time.sleep(0.20 if sent and first_read else 0.15)
        first_read = False
        raw = mc.get_coords()
        if raw is None or (type(raw) is int and raw == -1):
            stable.clear()
            if missed:
                raise RuntimeError("连续两次未取得实测位姿，请检查串口和控制器供电")
            missed = True
            log(f"[{label}] 实测位姿无应答，复核状态后仅重读坐标，不重发目标")
            motion_state(mc)
            continue
        actual = vector(raw, "实测位姿")
        moving = motion_state(mc)
        now = time.monotonic()
        pos, ang = pose_error(actual, target)
        dp, da = pose_error(actual, initial)
        displaced |= dp > 0.5 or da > 0.5
        last = f"运动 {moving}，位置误差 {pos:.2f} mm，角度误差 {ang:.2f}°，实测 {actual}"
        if now >= deadline:
            break
        # Vision re-measures XY on every correction. Keep Z bounded independently.
        outside = pos > pos_tol
        if horizontal:
            xy = math.dist(actual[:2], target[:2])
            dz = abs(actual[2] - target[2])
            outside = xy > pos_tol or dz > 3.0
            last += f"，水平误差 {xy:.2f} mm，高度误差 {dz:.2f} mm"
        if now >= next_log:
            log(f"[{label} {now-started:.1f}s] {last}")
            next_log = now + 1.0
        if moving or outside or ang > ang_tol or (require_motion and not displaced):
            if sent and not displaced and not plan_logged and now - started >= 0.6:
                plan = mc.get_angles_plan() if joints else mc.get_coords_plan()
                log(f"[{label}] 尚未检测到位移，当前规划{'角' if joints else '位姿'} {plan}")
                plan_logged = True
            stable.clear()
            if sent and not displaced and now - started >= 3:
                raise RuntimeError(f"已收到应答，3 秒未检测到位移，停止且不重发。{last}")
            continue
        if any(p > 0.5 or a > 0.5 for p, a in (pose_error(actual, item) for item in stable)):
            stable.clear()
        if not stable:
            since = now
        stable.append(actual)
        if len(stable) >= 3 and now - since >= settle:
            if joints is not None:
                measured = vector(mc.get_angles(), "实测关节角")
                if max(abs(a - b) for a, b in zip(measured, joints)) > 3.0:
                    raise RuntimeError(f"关节回读与逆解不一致：{measured}")
                if motion_state(mc) or time.monotonic() >= deadline:
                    break
            log(f"[{label}已到位] 连续 {len(stable)} 次停稳。{last}")
            return actual
    raise RuntimeError(f"未在超时前确认到位，已取消后续动作。{last}")


def move_coords(mc, target, speed, mode, timeout, pos_tol, ang_tol, settle, label, *, observation=False, horizontal=False):
    target = vector(target, "目标位姿")
    if (mode not in (0, 1) or not 1 <= speed <= 100 or
            not math.isfinite(timeout) or not math.isfinite(settle) or not 0 <= settle < timeout):
        raise RuntimeError("模式、速度或等待参数无效")
    deadline = time.monotonic() + timeout
    check_ready(mc)
    initial = read_coords(mc)
    pos, ang = pose_error(initial, target)
    # Even a 1 mm deliberate trial offset matters. Only skip an already reached observation.
    sent = mode != 0 or not observation or pos > pos_tol or ang > ang_tol
    joints = observation_angles(mc, target) if sent and mode == 0 else None
    if sent:
        if mc.get_fresh_mode() != 0 or motion_state(mc) or time.monotonic() >= deadline:
            raise RuntimeError("未确认静止和插补模式或准备超时，未发送目标")
        log(f"[{label}] 目标 {target}，速度 {speed}，{'关节' if joints else '直线'}")
        ack = mc.send_angles(joints, speed) if joints else mc.send_coords(target, speed, 1)
        if ack != 1:
            raise RuntimeError(f"指令应答异常 {ack}，执行状态未知，禁止重发")
        log(f"[{label}] 控制器已应答，等待实测到位")
    else:
        log(f"[{label}] 已在容差内，仅验证停稳")
    return wait_arrival(mc, target, initial, joints, sent, deadline, settle, pos_tol, ang_tol, label, horizontal)


def move_to(mc, target, args, label, mode=1, pos_tol=5.0, ang_tol=3.0, *, observation=False, horizontal=False):
    """Return only a measured, settled pose. Never switch paths on a fault."""
    try:
        return move_coords(mc, target, args.speed, mode, getattr(args, "move_timeout", 25.0),
                           pos_tol, ang_tol, getattr(args, "settle", 0.4), label, observation=observation,
                           horizontal=horizontal)
    except Exception as exc:
        raise RuntimeError(f"[{label}] {exc}") from exc
