"""Adaptive gripper calibration and feedback for 09 and 11."""
import math
import time
from .robot_link import check_ready, log

# 自适应夹爪完全张开时实机会偶发过冲到 101–105；未接夹爪固定为 255，通信异常为 -1。
GRIPPER_MAX_VALID = 105


def read_gripper(mc, retries=1, delay=0.12):
    """
    读夹爪开口值（开合方向由空夹标定确定）；读不到返回 None。
    255 等明确的未接夹爪/超范围状态直接返回 None，不无意义重试；
    仅在通信异常/返回 -1 时按 retries 重试。

    参数:
        mc      —— MyCobot280
        retries —— 通信异常重试次数
        delay   —— 重试间隔秒数
    返回:
        float 或 None
    """
    for attempt in range(max(1, int(retries))):
        try:
            v = mc.get_gripper_value()
        except Exception:
            v = None
        if v is None or (type(v) is int and v == -1):
            if attempt + 1 < retries:
                time.sleep(delay)
                continue
            return None
        try:
            v = float(v)
        except (TypeError, ValueError):
            return None
        if not math.isfinite(v) or v < 0 or v > GRIPPER_MAX_VALID:
            return None
        return v
    return None


def gripper_set(mc, flag, speed):
    """
    张开（flag=0）或闭合（flag=1）夹爪，并等待动作完成。

    参数:
        mc    —— MyCobot280
        flag  —— 0 张开 / 1 闭合
        speed —— 夹爪速度 1~100
    返回:
        无
    """
    try:
        check_ready(mc)
        if mc.set_gripper_state(int(flag), int(speed)) != 1:
            raise RuntimeError("未收到有效夹爪应答")
    except Exception as exc:
        raise RuntimeError("夹爪指令失败：%s" % exc) from exc
    time.sleep(1.0)


def _read_settled_gripper(mc, retries=3):
    samples = []
    for _ in range(13):
        if samples:
            time.sleep(0.18)
        value = read_gripper(mc, retries=retries)
        if value is None:
            return None
        samples.append(value)
        if len(samples) >= 4 and max(samples[-4:]) - min(samples[-4:]) <= 2:
            return value
    raise RuntimeError("夹爪读数持续变化，无法确认稳定开度，停止本批次")


def calibrate_gripper(mc, args):
    """
    实测夹爪张开值、空夹全闭值，并自动判定“越闭合读数变大还是变小”。

    参数:
        mc   —— MyCobot280
        args —— 命令行参数（grip_speed）
    返回:
        dict {"open": 张开读数, "close": 空夹全闭读数, "decreasing": bool}
        读数无效或开合幅度不足时抛出 RuntimeError
    说明:
        本机实测空夹全闭≈2、张开≈100，所以 decreasing=True：
        夹住方块时夹爪停在半路，读数比空夹全闭值明显大；
        滑落时夹爪继续闭合，读数会向空夹全闭值回落。
    """
    gripper_set(mc, 0, args.grip_speed)
    v_open = _read_settled_gripper(mc)
    if v_open is None:
        raise RuntimeError("夹爪张开读数无效，取消空夹标定")
    gripper_set(mc, 1, args.grip_speed)
    v_close = _read_settled_gripper(mc)
    if v_close is None or abs(v_close - v_open) < 5:
        raise RuntimeError(f"夹爪标定异常，张开 {v_open}，空夹闭合 {v_close}，取消后续动作")
    gripper_set(mc, 0, args.grip_speed)
    require_open(mc, v_open)
    decreasing = v_close < v_open
    log("[夹爪] 张开=%.0f，空夹全闭=%.0f → 闭合时读数%s（夹住物体时读数应%s空夹全闭值）"
               % (v_open, v_close, "变小" if decreasing else "变大",
                  "大于" if decreasing else "小于"))
    return {"open": v_open, "close": v_close, "decreasing": decreasing}


def contact_judge(g_close, grip, margin):
    """
    判断闭合夹爪后是否夹到了物体。

    参数:
        g_close —— 闭合后读到的夹爪值（可为 None）
        grip    —— calibrate_gripper() 结果（可为 None）
        margin  —— 夹住时读数与空夹全闭值至少要差的量
    返回:
        (是否夹到 bool, 说明文字)
    说明:
        夹住物体时夹爪被挡住停在半路：
        闭合读数变小型 → 读数 > 空夹全闭值 + margin 算夹到；
        闭合读数变大型 → 读数 < 空夹全闭值 - margin 算夹到。
    """
    if g_close is None or grip is None:
        raise RuntimeError("夹爪闭合读数无效，取消抬升")
    gap = (g_close - grip["close"]) if grip["decreasing"] else (grip["close"] - g_close)
    hit = gap >= float(margin)
    return hit, "闭合值 %.0f（空夹全闭 %.0f，差 %+.0f）" % (g_close, grip["close"], gap)


def slip_judge(g_close, g_vals, grip, slip_delta):
    """
    根据保持期间夹爪读数变化判断是否滑落。

    参数:
        g_close    —— 保持阶段起始读数（抬升完成时的读数）
        g_vals     —— 保持期间读到的读数列表
        grip       —— calibrate_gripper() 结果（可为 None）
        slip_delta —— 读数往全闭方向变超过该值算滑落
    返回:
        (滑落 bool, drift float 或 None)
    说明:
        滑落时物体离开手指，夹爪继续合拢：闭合读数变小型读数下降，
        闭合读数变大型读数上升；drift 统一取“往全闭方向的偏移量”。
    """
    if g_close is None or not g_vals or grip is None:
        raise RuntimeError("夹爪保持读数无效，不能判断是否滑落")
    if grip["decreasing"]:
        drift = g_close - min(g_vals)
    else:
        drift = max(g_vals) - g_close
    return drift > float(slip_delta), drift

def require_open(mc, expected, timeout=1.5):
    deadline = time.monotonic() + max(0.0, float(timeout))
    value = None
    while True:
        value = read_gripper(mc, retries=2)
        if value is not None and abs(value - expected) <= 5:
            time.sleep(0.15)
            second = read_gripper(mc, retries=2)
            if second is not None and abs(second - expected) <= 5 and abs(second - value) <= 2:
                return second
        if time.monotonic() >= deadline:
            break
        time.sleep(0.2)
    raise RuntimeError(f"未确认张爪，读数 {value}，空夹张开值 {expected}，取消后续动作")
