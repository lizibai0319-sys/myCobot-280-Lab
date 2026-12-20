"""Drive the real GUI worker and SDK with a fake serial link. No physical devices."""
from pathlib import Path
import struct
import subprocess
import sys
from types import SimpleNamespace
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "windows"))


def run(case):
    from pymycobot import MyCobot280
    from pymycobot.common import ProtocolCode as P
    import task_worker as worker

    command = "inspect" if case == "readonly" else "observe"
    action = next(a for a in worker.ACTIONS if a.command == command)
    assert action.devices == ("S" if command == "inspect" else "R")
    assert not action.claw
    frames = []
    mode = 1
    moved = False
    solution = (1674, -2116, -7288, 405, 0, -11825)
    actual = (465, -634, 4205, -9035, -88, -9008)
    goal = (2200, 0, 1900, 17999, 0, 4498)

    def write(robot, frame):
        frames.append(bytes(frame))

    def read(robot, code):
        nonlocal mode, moved
        frame = frames[-1]
        assert frame[3] == code
        if code == P.SEND_ANGLES:
            assert mode == 0 and frame[-2] == 10
            moved = case == "arrival"
            if case == "no_ack":
                return b""
            body = b"\x01"
        elif code == P.SET_FRESH_MODE:
            mode = frame[4]
            body = b"\x01"
        elif code in (P.GET_ANGLES, P.GET_ANGLES_PLAN, P.SOLVE_INV_KINEMATICS):
            angles = solution if moved or code == P.SOLVE_INV_KINEMATICS else (0,) * 6
            body = struct.pack(">6h", *angles)
        elif code in (P.GET_COORDS, P.GET_COORDS_PLAN):
            pose = goal if moved or len(frame) > 5 else actual
            body = struct.pack(">6h", *pose)
        elif code in (P.GET_JOINT_MIN_ANGLE, P.GET_JOINT_MAX_ANGLE):
            body = struct.pack(">h", -1600 if code == P.GET_JOINT_MIN_ANGLE else 1600)
        else:
            body = bytes([{
                P.IS_POWER_ON: 1, P.IS_MOVING: 0, P.IS_PAUSED: 0, P.GET_ERROR_INFO: 0,
                P.IS_ALL_SERVO_ENABLE: 1, P.IS_FREE_MODE: 0, P.GET_END_TYPE: 0,
                P.GET_REFERENCE_FRAME: 0, P.GET_FRESH_MODE: mode, P.STOP: 1,
            }[code]])
        return bytes([254, 254, len(body) + 2, code]) + body + b"\xfa"

    with patch("serial.Serial") as serial_ctor, patch.object(MyCobot280, "_write", write), \
            patch.object(MyCobot280, "_read", read), \
            patch.object(worker.launcher, "serial_ports", return_value=[SimpleNamespace(device="TEST")]), \
            patch.object(worker.launcher, "camera_devices", side_effect=AssertionError("camera opened")):
        rc = 0
        try:
            worker.run(action, action.defaults(), "TEST", None, False)
        except SystemExit as exc:
            rc = exc.code
    assert serial_ctor.called and serial_ctor.return_value.port == "TEST", serial_ctor.return_value.port
    codes = [frame[3] for frame in frames]
    assert codes.count(P.SEND_ANGLES) == int(command != "inspect"), codes
    assert codes.count(P.SET_FRESH_MODE) == int(command != "inspect")
    assert P.SET_GRIPPER_STATE not in codes and P.SEND_COORDS not in codes
    assert not any(code in codes for code in (P.CLEAR_ERROR_INFO, P.RESUME))
    assert codes.count(P.STOP) == int(case in ("stuck", "no_ack")), codes
    assert rc == int(case in ("stuck", "no_ack")), rc


if __name__ == "__main__":
    if len(sys.argv) == 2:
        run(sys.argv[1])
    else:
        for case in ("readonly", "arrival", "stuck", "no_ack"):
            result = subprocess.run([sys.executable, "-B", "-X", "utf8", __file__, case],
                                    capture_output=True, text=True, encoding="utf8", timeout=30)
            if result.returncode:
                raise RuntimeError(result.stdout[-1300:] + result.stderr)
            print("PASS 09 worker", case, flush=True)
