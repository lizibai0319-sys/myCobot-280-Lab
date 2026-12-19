"""Shared, measured pick, hold and replace sequence for block and fruit trials."""
import time
from . import motion, robot_link
from .gripper import _read_settled_gripper, contact_judge, gripper_set, read_gripper, require_open, slip_judge
from .motion import move_to

FAIL_MISS = "没碰到"
FAIL_SLIP = "滑落"


def pose_at(x, y, z, args):
    return [float(x), float(y), float(z), float(args.rx), float(args.ry), float(args.rz)]


def observation_pose(args):
    return pose_at(args.base_x, args.base_y, args.obs_z, args)


def run_one_trial(mc, cap, args, scale, cfg, grip, object_name, offset_mm, trial_id, win, *, fields, student, align, compensate, fmt_num):
    """
    做一次完整抓取试验，返回一行 CSV 字典。

    参数:
        mc          —— MyCobot280
        cap         —— 相机
        args        —— 命令行参数
        scale       —— calibrate_view() 结果（像素↔毫米、方向符号）
        cfg         —— 标定数据
        grip        —— calibrate_gripper() 结果（可为 None）
        object_name —— 物体名（写入 object_type）
        offset_mm   —— 设定偏移（mm）
        trial_id    —— 试验编号
        win         —— MeasureView 或 None（有则在各步骤刷新预览窗口）
    返回:
        row 字典（fields 各列），并已回到观察位
    说明:
        试验失败写入失败行。运动或通信故障抛出异常并停止整批试验。
    """
    row = {k: "" for k in fields}
    now = time.strftime("%Y-%m-%d %H:%M:%S")
    row.update({
        "trial_id": trial_id, "student_id": student, "object_type": object_name,
        "height_z": fmt_num(args.grasp_z, 1), "bias_or_gain_setting": fmt_num(offset_mm, 1),
        "success": 0, "damage": 0, "notes": "", "date": now,
        "bias_set_mm": fmt_num(offset_mm, 1), "bias_axis": args.bias_axis,
        "grasp_z_cmd": fmt_num(args.grasp_z, 1), "lift_mm": fmt_num(args.lift_mm, 1),
        "hold_time_s": fmt_num(args.hold_time, 1),
    })
    if grip is not None:
        row["grip_empty_value"] = fmt_num(grip["close"], 0)
    obs = observation_pose(args)

    def back_to_obs():
        """先确认竖直抬升，再允许水平返回。"""
        cur = robot_link.read_coords(mc)
        up = pose_at(cur[0], cur[1], args.obs_z, args)
        move_to(mc, up, args, "收尾抬升", mode=1)
        move_to(mc, obs, args, "回观察位", mode=1)

    def finish(failure_mode, notes):
        """未夹住或疑似滑落时在抓取位张爪，复核后回观察位。"""
        if failure_mode:
            row["failure_mode"] = failure_mode
        if notes:
            row["notes"] = notes
        if failure_mode == FAIL_SLIP:
            move_to(mc, grasp, args, "疑似滑落，先下降放回")
        gripper_set(mc, 0, args.grip_speed)
        require_open(mc, grip["open"], timeout=max(1.5, float(args.release_wait)))
        back_to_obs()
        if win is not None:
            win.pump(cap, "trial %d  done  success=0" % trial_id)
        return row

    # 0) 确保在观察位
    move_to(mc, obs, args, "观察位", mode=0, observation=True)

    # 1) 视觉对中
    ali = align(mc, cap, args, scale, cfg,
                            label="trial %d 对中" % trial_id, win=win)
    if ali is None:
        row.update(failure_mode="视觉对中失败", notes="目标丢失、不稳定或未收敛，未下降")
        return row
    if "align_iter" in fields:
        row["align_iter"] = ali["iter"]
    if "grip_open_value" in fields:
        row["grip_open_value"] = fmt_num(grip["open"], 0)
    row["align_u"] = fmt_num(ali["u"], 1)
    row["align_v"] = fmt_num(ali["v"], 1)
    row["align_u_err"] = fmt_num(ali["u_err"], 2)
    row["align_v_err"] = fmt_num(ali["v_err"], 2)
    align_pose = ali["pose"]

    # 2) 由“相机对物体”换算到“夹爪中心对物体”，再加设定偏移
    off_x, off_y = compensate(cfg, args)
    center_x = align_pose[0] + off_x
    center_y = align_pose[1] + off_y
    bias = float(offset_mm)
    if args.bias_axis == "x":
        cmd_x, cmd_y = center_x + bias, center_y
    else:
        cmd_x, cmd_y = center_x, center_y + bias
    row["center_x"] = fmt_num(center_x, 2)
    row["center_y"] = fmt_num(center_y, 2)
    row["cmd_x"] = fmt_num(cmd_x, 2)
    row["cmd_y"] = fmt_num(cmd_y, 2)

    # 3) 在观察高度移到夹爪中心 + 偏移处，再竖直下降到抓取高度
    high = pose_at(cmd_x, cmd_y, args.obs_z, args)
    grasp = pose_at(cmd_x, cmd_y, args.grasp_z, args)
    lift = pose_at(cmd_x, cmd_y, args.grasp_z + args.lift_mm, args)
    # Read-only endpoint checks before committing to the pick. Not a path guarantee.
    for endpoint in (high, grasp, lift):
        motion.observation_angles(mc, endpoint)
    motion.verify_observation(mc, align_pose)
    move_to(mc, high, args, "trial %d 移上方" % trial_id)
    g_actual = move_to(mc, grasp, args, "trial %d 下降" % trial_id)
    row["grasp_x"] = fmt_num(g_actual[0], 2)
    row["grasp_y"] = fmt_num(g_actual[1], 2)
    row["grasp_z_actual"] = fmt_num(g_actual[2], 2)
    row["actual_bias_x"] = fmt_num(g_actual[0] - center_x, 2)
    row["actual_bias_y"] = fmt_num(g_actual[1] - center_y, 2)
    if win is not None:
        win.pump(cap, "trial %d  grasp  bias %+.1fmm" % (trial_id, bias))

    # 4) 闭合夹爪，读闭合值判断有没有夹到
    # Recheck the pose after GUI drawing and immediately before contact.
    verify = robot_link.read_coords(mc)
    mm, deg = motion.pose_error(verify, grasp)
    if mm > 5 or deg > 3:
        raise RuntimeError("抓取位发生变化，取消闭合")
    gripper_set(mc, 1, args.grip_speed)
    time.sleep(float(args.close_wait))
    g_close = _read_settled_gripper(mc)
    row["grip_close_value"] = "" if g_close is None else fmt_num(g_close, 0)
    if win is not None:
        win.pump(cap, "trial %d  close  g=%s" % (trial_id, "NA" if g_close is None else "%.0f" % g_close))
    contact, contact_note = contact_judge(g_close, grip, args.contact_margin)
    row["notes"] = contact_note
    if not contact:
        return finish(FAIL_MISS, contact_note)

    # 5) 抬高，保持 hold_time，看夹爪有没有继续闭合（滑落）
    l_actual = move_to(mc, lift, args, "trial %d 抬起" % trial_id)
    row["lift_z_actual"] = fmt_num(l_actual[2], 2)

    # 从闭合到保持结束，抬升途中的变化也计入滑落。
    g_lift = read_gripper(mc, retries=3)
    if g_lift is None:
        raise RuntimeError("抬起后夹爪读数无效")
    g_base = g_close
    hold_start = time.monotonic()
    g_vals = [g_lift]
    while True:
        g_now = read_gripper(mc, retries=3)
        if g_now is None:
            raise RuntimeError("保持期间夹爪读数无效")
        g_vals.append(g_now)
        if win is not None:
            win.pump(cap, "trial %d  hold  g=%s"
                     % (trial_id, "NA" if g_now is None else "%.0f" % g_now))
        if time.monotonic() - hold_start >= float(args.hold_time):
            break
        time.sleep(0.2)
    g_end = g_vals[-1] if g_vals else None
    row["grip_end_value"] = "" if g_end is None else fmt_num(g_end, 0)
    slipped, drift = slip_judge(g_base, g_vals, grip, args.slip_delta)
    if drift is not None:
        row["grip_drift"] = fmt_num(drift, 1)

    if slipped:
        return finish(FAIL_SLIP, "抬升/保持期间夹爪向闭合方向变化 %.1f（从 %.0f 到 %.0f）"
                      % (drift, g_base, g_end))

    # 6) 成功：下降放回原处、张开、抬起、回观察位
    row["success"] = 1
    row["failure_mode"] = ""
    row["notes"] = (row["notes"] + "；" if row["notes"] else "") + "夹住并保持 %.1f s" % args.hold_time
    back = pose_at(cmd_x, cmd_y, args.grasp_z, args)
    move_to(mc, back, args, "trial %d 放回" % trial_id)
    gripper_set(mc, 0, args.grip_speed)
    time.sleep(float(args.release_wait))
    require_open(mc, grip["open"], timeout=max(1.5, float(args.release_wait)))
    back_to_obs()
    if win is not None:
        win.pump(cap, "trial %d  done  OK" % trial_id)
    return row
