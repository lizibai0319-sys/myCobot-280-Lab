"""Offline 09 regression. Physical serial and camera access are replaced."""
import csv
import io
from contextlib import redirect_stdout
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import Mock, patch

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(next(ROOT.glob("09_*"))))
import offset_place as task
from lab_control import gripper, motion, robot_link, grasp


class Clock:
    now = 0.

    def time(self):
        return self.now

    monotonic = time

    def sleep(self, seconds):
        self.now += seconds
        if self.now > 150:
            raise AssertionError("unbounded wait")

    def strftime(self, fmt):
        return "2026-01-01 00:00:00"


OBS = [220., 0., 190., 180., 0., 45.]


JOINTS = [16.74, -21.16, -72.88, 4.05, 0., -118.25]


class Robot:
    def __init__(self, fault=""):
        self.pose = [45., -63., 420., -90., 0., -90.]
        self.events = []
        self.fault = fault
        self.target = None
        self.samples = 0
        self.grip = 100
        self.fresh = 1
        self.closed = False

    def close(self):
        self.closed = True

    def is_all_servo_enable(self):
        return int(self.fault != "servo")

    def is_free_mode(self):
        return int(self.fault == "free")

    def get_end_type(self):
        return 0

    def get_reference_frame(self):
        return int(self.fault == "frame")

    def get_angles(self):
        return JOINTS.copy() if self.target and self.fault != "mismatch" else [0]*6

    get_angles_plan = get_angles

    def get_coords_plan(self):
        return self.pose

    def get_joint_min_angle(self, i):
        return -50 if self.fault == "limit" else -160

    def get_joint_max_angle(self, i):
        return 160

    def solve_inv_kinematics(self, target, current):
        self.desired = target
        return None if self.fault == "ik" else JOINTS.copy()

    def angles_to_coords(self, joints):
        return [0]*6 if self.fault == "fk" else self.desired.copy()

    def send_angles(self, joints, speed):
        assert joints == JOINTS
        return self.send_coords(self.desired, speed, 0)


    def is_power_on(self):
        return 1

    def is_paused(self):
        return int(self.fault == "paused" and self.target is not None)

    def get_error_information(self):
        return 33 if self.target and self.fault == "error" else 0

    def is_moving(self):
        return int(self.target is not None and (self.samples < 3 or self.fault == "moving"))

    def get_fresh_mode(self):
        return self.fresh

    def set_fresh_mode(self, value):
        if self.fault != "mode":
            self.fresh = value

    def get_coords(self):
        if self.target:
            self.samples += 1
            if self.fault == "bad_read":
                return [float("nan")] * 6
            if self.fault == "cancel":
                raise KeyboardInterrupt
            if self.fault != "stuck" and not (self.fault == "descent" and self.target[2] < 120):
                self.pose = self.target.copy()
                self.pose[3] = -180.0
                if self.fault == "drift":
                    self.pose[0] += self.samples % 2
        return self.pose.copy()

    def send_coords(self, coords, speed, mode):
        assert self.fresh == 0 and not self.is_moving()
        self.events.append(("move", coords, mode))
        self.target = coords
        self.samples = 0
        return -1 if self.fault == "nack" else 1

    def get_gripper_value(self):
        return 255 if self.fault == "no_gripper" else self.grip

    def set_gripper_state(self, flag, speed):
        self.events.append(("grip", flag, self.pose[2]))
        self.grip = 100 if flag == 0 else (30 if self.pose[2] < 120 else 2)

        return 1

    def stop(self):
        self.events.append(("stop",))
        return 1


class Camera:
    def __init__(self, robot, clock):
        self.robot = robot
        self.clock = clock

    def grab(self):
        self.clock.sleep(.04)
        return True

    def read(self):
        # Moving the robot shifts the synthetic green target across the image.
        x,y = self.robot.pose[:2]
        u,v = round(352 - (y-OBS[1])*3), round(280 - (x-OBS[0])*3)
        image = np.zeros((480,640,3),np.uint8)
        cv2.rectangle(image,(u-18,v-18),(u+18,v+18),(0,255,0),-1)
        return True,image

    def release(self):
        pass


class Test09(unittest.TestCase):
    def test_sdk_no_replay(self):
        import struct
        from pymycobot import MyCobot280
        from pymycobot.common import ProtocolCode as P
        with patch("serial.Serial"), patch("time.sleep"), patch.object(MyCobot280, "_write") as write:
            mc = robot_link.connect_robot("SIMULATED", 115200)
            for code, invoke in [
                (P.SEND_ANGLES, lambda: mc.send_angles(JOINTS.copy(), 10)),
                (P.SEND_COORDS, lambda: mc.send_coords(OBS.copy(), 10, 1)),
                (P.SET_GRIPPER_STATE, lambda: mc.set_gripper_state(1, 35)),
            ]:
                for ack in (None, b"bad", bytes((254,254,3,code,0,250)), bytes((254,254,3,code,1,250))):
                    mc._read = Mock(return_value=ack)
                    write.reset_mock()
                    if ack and ack[-2] == 1:
                        self.assertEqual(invoke(), 1)
                    else:
                        with self.assertRaises(RuntimeError):
                            invoke()
                    write.assert_called_once()
                    frame = bytes(write.call_args.args[0])
                    self.assertEqual(frame[3], code)
                    if code == P.SEND_ANGLES:
                        self.assertEqual(struct.unpack(">6hB",frame[4:-1]),tuple(int(x*100) for x in JOINTS)+(10,))
                    if code == P.SEND_COORDS:
                        self.assertEqual(struct.unpack(">6hBB",frame[4:-1]),(2200,0,1900,18000,0,4500,10,1))
            mc.close()

    def test_diagnose_without_writes(self):
        for fault in ("", "servo", "free", "frame", "limit", "ik", "fk"):
            self.assertEqual(self.exercise("inspect", fault), int(bool(fault)), self.logs)
            self.assertEqual(self.events, [])
            self.assertEqual(self.robot.fresh, 1)

    def test_observe_without_gripper(self):
        self.assertEqual(self.exercise("observe", "no_gripper"),0,self.logs)
        self.assertEqual(self.events,[("move",OBS,0)])

    def test_preflight(self):
        for fault in ("servo","free","frame","limit","ik","fk","mode"):
            self.assertEqual(self.exercise("measure",fault),1,self.logs)
            self.assertEqual(self.events,[("stop",)])

    def test_ack_but_no_displacement(self):
        self.assertEqual(self.exercise("observe","stuck"),1,self.logs)
        self.assertIn("3 秒未检测到位移",self.logs)
        self.assertLess(self.clock.now,3.3)
        self.assertEqual(self.events,[("move",OBS,0),("stop",)])

    def exercise(self, command, fault=""):
        robot, clock = Robot(fault), Clock()
        self.robot, self.clock = robot, clock
        if fault == "already":
            robot.pose = OBS.copy()
        view = Mock(enabled=False)
        view.wait_confirm.return_value = fault != "decline"

        def open_camera(index):
            self.assertEqual(robot.pose[:3], OBS[:3])
            self.assertFalse(robot.is_moving())
            if fault != "already":
                self.assertGreaterEqual(robot.samples, 5)
            robot.events.append(("camera", clock.now))
            return Camera(robot,clock)

        with tempfile.TemporaryDirectory() as td, patch.object(task,"time",clock), \
                patch.object(task.common,"time",clock), patch.object(robot_link,"connect_robot",return_value=robot), \
                patch.object(motion,"time",clock), patch.object(gripper,"time",clock), patch.object(grasp,"time",clock), \
                patch.object(task.common,"open_camera",side_effect=open_camera), \
                patch.object(task,"MeasureView",return_value=view), redirect_stdout(io.StringIO()) as output:
            argv = [command, "--move-timeout","5"]
            path = Path(td)/"measure.csv"
            if command == "measure":
                argv += ["--offsets","0","--trials","1","--csv",str(path)]
            args = task.build_parser().parse_args(argv)
            with patch.object(task, "DATA_DIR", td):
                rc = task.run_hardware(args)
            self.assertTrue(robot.closed)
            self.logs = output.getvalue()
            self.events = robot.events
            self.rows = []
            if path.exists():
                with path.open(encoding="utf-8-sig",newline="") as stream:
                    self.rows = list(csv.DictReader(stream))
            return rc

    def test_coordinate_dropout(self):
        for persistent in (False, True):
            board, clock = Robot(), Clock()
            board.fresh = 0
            board.pose = OBS.copy()
            read = board.get_coords
            def simulate_read():
                if board.target and (persistent or not board.samples):
                    board.samples += 1
                    return -1
                return read()
            board.get_coords = simulate_read
            with patch.object(motion, "time", clock), redirect_stdout(io.StringIO()):
                args = task.build_parser().parse_args(["probe"])
                def probe():
                    with robot_link.session(args) as mc:
                        motion.move_to(mc, [228., *OBS[1:]], args, "粗测+X", horizontal=True, pos_tol=1.5)
                with patch.object(robot_link, "connect_robot", return_value=board):
                    if persistent:
                        with self.assertRaisesRegex(RuntimeError, "连续两次"):
                            probe()
                    else:
                        probe()
            self.assertEqual([e[0] for e in board.events], ["move", "stop"] if persistent else ["move"])

    def test_measured_alignment_replay(self):
        goal = [204.103, 9.863, 190.5, 180., 0., 45.]
        initial = [207.4, 10.1, 190.5, -179.8, .2, 45.87]
        for z, horizontal, passed in [(192.2,True,True),(194.,True,False),(192.2,False,False)]:
            board, clock = Robot(), Clock()
            board.pose = [204., 8.9, z, 179.82, -.59, 45.]
            with patch.object(motion,"time",clock), redirect_stdout(io.StringIO()):
                def wait():
                    return motion.wait_arrival(board, goal, initial, None, True, 2, .4, 1.5, 3., "对中", horizontal)
                if passed:
                    self.assertEqual(wait(), board.pose)
                else:
                    with self.assertRaises(RuntimeError):
                        wait()

    def test_full_grasp(self):
        self.assertEqual(self.exercise("measure"),0,self.logs)
        self.assertEqual(self.events[0],("move",OBS,0))
        self.assertEqual(self.events[1][0],"camera")
        self.assertLess(self.events[1][1],2)
        self.assertEqual([e[1] for e in self.events if e[0]=="grip"],[0,1,0,1,0])
        moves = [e for e in self.events if e[0]=="move"]
        self.assertEqual(sum(e[2]==0 for e in moves),1)
        self.assertEqual([e[1][2] for e in moves[-5:]],[111.7,171.7,111.7,190.,190.])
        self.assertEqual(moves[-1][1],OBS)
        self.assertEqual(self.rows[0]["success"],"1")

    def test_probe_and_already_at_target(self):
        for case in ("","already"):
            self.assertEqual(self.exercise("probe",case),0,self.logs)
            self.assertEqual(self.events[0][0],"camera" if case else "move")
            self.assertTrue(all(e[1][2]==190 for e in self.events if e[0]=="move"))

    def test_observation_failure(self):
        for command in ("probe","measure"):
            for fault in ("error","paused","moving","bad_read","stuck","drift","no_gripper","nack","mismatch"):
                with self.subTest(command=command,fault=fault):
                    self.assertEqual(self.exercise(command,fault),1,self.logs)
                    expected = [] if fault=="no_gripper" else [("move",OBS,0)]
                    self.assertEqual(self.events,expected+[("stop",)])
                    self.assertEqual(self.rows,[])

    def test_decline_does_not_open_gripper_or_return(self):
        self.assertEqual(self.exercise("measure","decline"),1)
        self.assertEqual([e[0] for e in self.events],["move","camera","stop"])

    def test_failed_descent_does_not_grasp_or_retry(self):
        self.assertEqual(self.exercise("measure","descent"),1,self.logs)
        self.assertEqual(self.events[-2][1][2],111.7)
        self.assertEqual(self.events[-1],("stop",))
        self.assertEqual([e[1] for e in self.events if e[0]=="grip"],[0,1,0])
        self.assertEqual(self.rows,[])

    def test_interrupt(self):
        self.assertEqual(self.exercise("measure","cancel"),130)
        self.assertEqual(self.events,[("move",OBS,0),("stop",)])


if __name__ == "__main__":
    unittest.main(verbosity=2)
