"""Regression tests for bugs identified in the full project audit."""
from contextlib import redirect_stdout
import io
import os
from pathlib import Path
import sys
import unittest
from unittest.mock import Mock, patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "windows"))

import demo_arrival
from lab_control import gripper, motion, robot_link


class Clock:
    now = 0.0

    def time(self):
        return self.now

    monotonic = time

    def sleep(self, seconds):
        self.now += seconds
        if self.now > 100:
            raise AssertionError("unbounded sleep")


class TestAuditFixes(unittest.TestCase):
    def test_demo_send_checked_and_stall_fail_fast(self):
        clock = Clock()
        mc = Mock()
        mc.is_power_on.return_value = 1
        mc.is_paused.return_value = 0
        mc.is_moving.return_value = 0
        mc.get_error_information.return_value = 0
        mc.is_all_servo_enable.return_value = 1
        mc.is_free_mode.return_value = 0
        mc.get_fresh_mode.return_value = 0
        mc.get_angles.return_value = [70.0, 26.0, -41.0, 24.0, 0.0, -118.0]
        mc.get_angles_plan.return_value = [70.0, 26.0, -41.0, 24.0, 0.0, -118.0]
        mc.is_in_position.return_value = 0
        mc.stop.return_value = 1

        # Reject bad ack immediately without waiting.
        mc.send_angles.return_value = -1
        with patch.object(demo_arrival, "time", clock), redirect_stdout(io.StringIO()):
            with self.assertRaisesRegex(RuntimeError, "未获确认"):
                demo_arrival.send_checked(mc, "软归零", [0] * 6, mc.send_angles, [0] * 6, 20)

        # Reject acknowledged command that produces zero displacement well before 20s timeout.
        mc.send_angles.return_value = 1
        out = io.StringIO()
        with patch.object(demo_arrival, "time", clock), redirect_stdout(out):
            initial = demo_arrival.send_checked(mc, "软归零", [0] * 6, mc.send_angles, [0] * 6, 20)
            with self.assertRaisesRegex(RuntimeError, "完全未动"):
                demo_arrival.wait_arrival(mc, [0] * 6, timeout=20, initial=initial)
        self.assertLess(clock.now, 5.0)
        self.assertIn("规划值", out.getvalue())
        self.assertIn("刷新模式", out.getvalue())
        mc.stop.assert_called_once()

    def test_demo_prepare_sets_interpolation_mode_and_checks_servos(self):
        clock = Clock()
        mc = Mock()
        state = {"mode": 1, "servo": 1, "free": 0}
        mc.is_power_on.return_value = 1
        mc.is_paused.return_value = 0
        mc.is_moving.return_value = 0
        mc.get_error_information.return_value = 0
        mc.is_all_servo_enable.side_effect = lambda: state["servo"]
        mc.is_free_mode.side_effect = lambda: state["free"]
        mc.get_fresh_mode.side_effect = lambda: state["mode"]
        mc.set_fresh_mode.side_effect = lambda m: (state.__setitem__("mode", m) or 1)

        with patch.object(demo_arrival, "time", clock), redirect_stdout(io.StringIO()):
            demo_arrival.prepare_demo(mc)
        self.assertEqual(state["mode"], 0)
        mc.stop.assert_not_called()

        state["servo"] = 0
        with patch.object(demo_arrival, "time", clock), redirect_stdout(io.StringIO()):
            with self.assertRaisesRegex(RuntimeError, "使能"):
                demo_arrival.prepare_demo(mc)

        state["servo"], state["free"] = 1, 1
        with patch.object(demo_arrival, "time", clock), redirect_stdout(io.StringIO()):
            with self.assertRaisesRegex(RuntimeError, "拖动"):
                demo_arrival.prepare_demo(mc)

    def test_stop_robot_retries_on_nack(self):
        clock = Clock()
        mc = Mock()
        mc.stop.side_effect = [-1, 0, 1]
        with patch.object(robot_link, "time", clock):
            self.assertEqual(robot_link.stop_robot(mc), 1)
        self.assertEqual(mc.stop.call_count, 3)

        mc2 = Mock()
        mc2.stop.side_effect = [-1, -1, 1]
        with patch.object(demo_arrival, "time", clock):
            self.assertEqual(demo_arrival.stop_robot(mc2), 1)
        self.assertEqual(mc2.stop.call_count, 3)

    def test_motion_resets_missed_pose_counter(self):
        clock = Clock()
        goal = [220.0, 0.0, 190.0, 180.0, 0.0, 45.0]
        initial = [212.0, 0.0, 190.0, 180.0, 0.0, 45.0]
        seq = iter([-1, [216.0, 0.0, 190.0, 180.0, 0.0, 45.0], -1, goal, goal, goal])
        mc = Mock()
        mc.get_coords.side_effect = lambda: next(seq)
        mc.is_power_on.return_value = 1
        mc.is_paused.return_value = 0
        mc.is_moving.return_value = 0
        mc.get_error_information.return_value = 0
        with patch.object(motion, "time", clock), redirect_stdout(io.StringIO()):
            result = motion.wait_arrival(mc, goal, initial, None, True, 10.0, 0.2, 1.5, 3.0, "test", True)
        self.assertEqual(result, goal)

    def test_motion_state_retries_transient_glitch_not_real_fault(self):
        clock = Clock()
        mc = Mock()
        mc.is_power_on.return_value = 1
        mc.is_paused.side_effect = [-1, 0]
        mc.is_moving.return_value = 0
        mc.get_error_information.return_value = 0
        with patch.object(robot_link, "time", clock):
            self.assertEqual(robot_link.motion_state(mc), 0)
        self.assertEqual(mc.is_paused.call_count, 2)

        mc_fault = Mock()
        mc_fault.is_power_on.return_value = 1
        mc_fault.is_paused.return_value = 1
        mc_fault.is_moving.return_value = 0
        mc_fault.get_error_information.return_value = 0
        with patch.object(robot_link, "time", clock):
            with self.assertRaisesRegex(RuntimeError, "暂停 1"):
                robot_link.motion_state(mc_fault)
        self.assertEqual(mc_fault.is_paused.call_count, 1)

        mc_burst = Mock()
        mc_burst.is_power_on.side_effect = [-1, -1, 1]
        mc_burst.is_paused.side_effect = [-1, -1, 0]
        mc_burst.is_moving.return_value = 0
        mc_burst.get_error_information.return_value = 0
        with patch.object(robot_link, "time", clock), redirect_stdout(io.StringIO()):
            self.assertEqual(robot_link.motion_state(mc_burst), 0)
        self.assertEqual(mc_burst.is_power_on.call_count, 3)

        mc_ang = Mock()
        mc_ang.is_power_on.return_value = 1
        mc_ang.is_moving.return_value = 0
        mc_ang.is_paused.return_value = 0
        mc_ang.get_error_information.return_value = 0
        mc_ang.get_angles.side_effect = [-1, [0.0] * 6]
        with patch.object(robot_link, "time", clock), redirect_stdout(io.StringIO()):
            robot_link.recover_stationary(mc_ang, quiet=True)
        self.assertEqual(mc_ang.get_angles.call_count, 2)

    def test_gripper_retries_transient_and_waits_to_open(self):
        clock = Clock()
        mc = Mock()
        mc.get_gripper_value.side_effect = [-1, 80, 90, 99, 99]
        with patch.object(gripper, "time", clock):
            self.assertEqual(gripper.require_open(mc, 100.0, timeout=1.5), 99.0)

        mc_none = Mock()
        mc_none.get_gripper_value.return_value = 255
        with patch.object(gripper, "time", clock):
            self.assertIsNone(gripper.read_gripper(mc_none, retries=3))
        self.assertEqual(mc_none.get_gripper_value.call_count, 1)

        mc_over = Mock()
        mc_over.get_gripper_value.return_value = 101
        with patch.object(gripper, "time", clock):
            self.assertEqual(gripper.read_gripper(mc_over, retries=1), 101.0)

        mc_ready = Mock()
        mc_ready.is_power_on.return_value = 1
        mc_ready.is_paused.return_value = 0
        mc_ready.is_moving.return_value = 0
        mc_ready.get_error_information.return_value = 0
        mc_ready.is_all_servo_enable.side_effect = [-1, 1, 1]
        mc_ready.is_free_mode.side_effect = [-1, 0]
        mc_ready.get_end_type.return_value = 0
        mc_ready.get_reference_frame.return_value = 0
        with patch.object(robot_link, "time", clock), redirect_stdout(io.StringIO()):
            robot_link.check_ready(mc_ready)
        self.assertEqual(mc_ready.is_all_servo_enable.call_count, 3)
        self.assertEqual(mc_ready.is_free_mode.call_count, 2)

        mc_servo_off = Mock()
        mc_servo_off.is_power_on.return_value = 1
        mc_servo_off.is_paused.return_value = 0
        mc_servo_off.is_moving.return_value = 0
        mc_servo_off.get_error_information.return_value = 0
        mc_servo_off.is_all_servo_enable.return_value = 0
        mc_servo_off.is_servo_enable.side_effect = lambda i: 0 if i == 4 else 1
        mc_servo_off.get_servo_temps.return_value = [29, 34, 30, 46, 34, 34]
        with patch.object(robot_link, "time", clock), redirect_stdout(io.StringIO()):
            with self.assertRaisesRegex(RuntimeError, "J4=0"):
                robot_link.check_ready(mc_servo_off)
        self.assertEqual(mc_servo_off.is_all_servo_enable.call_count, 4)

        mc_servo_glitch = Mock()
        mc_servo_glitch.is_power_on.return_value = 1
        mc_servo_glitch.is_paused.return_value = 0
        mc_servo_glitch.is_moving.return_value = 0
        mc_servo_glitch.get_error_information.return_value = 0
        mc_servo_glitch.is_all_servo_enable.side_effect = [0, 1, 1]
        mc_servo_glitch.is_free_mode.return_value = 0
        mc_servo_glitch.get_end_type.return_value = 0
        mc_servo_glitch.get_reference_frame.return_value = 0
        with patch.object(robot_link, "time", clock), redirect_stdout(io.StringIO()):
            robot_link.check_ready(mc_servo_glitch)
        self.assertEqual(mc_servo_glitch.is_all_servo_enable.call_count, 3)

        mc_obs = Mock()
        mc_obs.get_angles.side_effect = [-1, [0.0] * 6]
        mc_obs.solve_inv_kinematics.side_effect = [-1, [16.74, -21.16, -72.88, 4.05, 0.0, -118.25]]
        mc_obs.get_joint_min_angle.return_value = -160
        mc_obs.get_joint_max_angle.return_value = 160
        mc_obs.angles_to_coords.return_value = [220.0, 0.0, 190.0, 180.0, 0.0, 45.0]
        with patch.object(robot_link, "time", clock), redirect_stdout(io.StringIO()):
            sol = motion.observation_angles(mc_obs, [220.0, 0.0, 190.0, 180.0, 0.0, 45.0])
        self.assertEqual(len(sol), 6)
        self.assertEqual(mc_obs.get_angles.call_count, 2)
        self.assertEqual(mc_obs.solve_inv_kinematics.call_count, 2)

        mc_no_ik = Mock()
        mc_no_ik.get_angles.return_value = [0.0] * 6
        mc_no_ik.solve_inv_kinematics.return_value = "No solution for conversion"
        with patch.object(robot_link, "time", clock), redirect_stdout(io.StringIO()):
            with self.assertRaisesRegex(RuntimeError, "No solution"):
                motion.observation_angles(mc_no_ik, [999.0, 0.0, 190.0, 180.0, 0.0, 45.0])
        self.assertEqual(mc_no_ik.solve_inv_kinematics.call_count, 1)

    def test_startup_scripts_never_stop_or_clear_errors(self):
        import importlib
        for folder, mod_name in [
            ("03_仅机械臂_进阶", "keyboard_teleop"),
            ("06_相机与夹爪", "jog_capture"),
            ("07_手眼标定/capture_handeye", "handeye_capture"),
        ]:
            path = str(ROOT / folder)
            sys.path.insert(0, path)
            try:
                mod = importlib.import_module(mod_name)
                mc = Mock()
                mc.get_angles.return_value = [0.0] * 6
                mc.is_power_on.return_value = 1
                mc.is_moving.return_value = 0
                mc.is_paused.return_value = 1
                mc.get_error_information.return_value = 0
                with patch.object(mod, "MyCobot280", return_value=mc):
                    if mod_name == "keyboard_teleop":
                        r, _ = mod.connect_robot("TEST", 115200)
                        with self.assertRaisesRegex(RuntimeError, "暂停 1"):
                            mod.prepare_robot(r)
                    else:
                        with self.assertRaisesRegex(RuntimeError, "暂停 1"):
                            mod.connect_robot("TEST", 115200)
                        mc.close.assert_called_once()
                mc.stop.assert_not_called()
                mc.clear_error_information.assert_not_called()
            finally:
                sys.path.pop(0)
                sys.modules.pop(mod_name, None)

    def test_08_poll_stdin_ignores_arrow_prefix_and_10_validates(self):
        sys.path.insert(0, str(ROOT / "08_抓得准_比例尺"))
        try:
            import scale_k
            seq = iter(["\xe0", "H"])
            fake_msvcrt = Mock(kbhit=Mock(return_value=True), getwch=Mock(side_effect=lambda: next(seq)))
            with patch.object(os, "name", "nt"), patch.dict(sys.modules, {"msvcrt": fake_msvcrt}):
                self.assertIsNone(scale_k._poll_stdin())
        finally:
            sys.path.pop(0)
            sys.modules.pop("common", None)
            sys.modules.pop("scale_k", None)

        sys.path.insert(0, str(ROOT / "10_动得顺_增益"))
        try:
            import gain_converge
            args = gain_converge.build_parser().parse_args(["probe", "--align-gain", "-1"])
            with self.assertRaisesRegex(ValueError, "增益"):
                gain_converge.validate(args)
            args2 = gain_converge.build_parser().parse_args(["measure", "--trials", "0"])
            with self.assertRaisesRegex(ValueError, "trials"):
                gain_converge.validate(args2)
        finally:
            sys.path.pop(0)
            sys.modules.pop("common", None)
            sys.modules.pop("gain_converge", None)

    def test_catalog_enforces_30mm_clearance(self):
        from catalog import ACTIONS
        action = next(a for a in ACTIONS if a.group == "09" and a.command == "measure")
        params = action.defaults()
        params["grasp-z"] = "170"
        params["obs-z"] = "190"
        with self.assertRaisesRegex(ValueError, "30 mm"):
            action.arguments(params)


if __name__ == "__main__":
    unittest.main(verbosity=2)
