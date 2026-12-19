"""Run experiments 08–11 in temporary installations, using synthetic camera frames and no hardware."""
from contextlib import ExitStack, redirect_stdout
import csv
import importlib
import io
import os
from pathlib import Path
import shutil
import sys
import tempfile
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parent))
os.environ["MPLBACKEND"] = "Agg"
from test_09 import Clock, Robot, Camera, OBS, ROOT
from lab_control import motion, robot_link, gripper, grasp
import cv2



class BatchClock(Clock):
    def sleep(self, seconds):
        self.now += seconds
        if self.now > 3000:
            raise AssertionError("unbounded batch")


class Board(Robot):
    def send_coords(self, coords, speed, mode):
        if self.fault == "later" and mode == 1:
            self.fault = "stuck"
        return super().send_coords(coords, speed, mode)

    def send_angles(self, joints, speed):
        if self.fresh == 1:
            self.manual = joints
            self.events.append(("jog", joints))
            return 1
        result = super().send_angles(joints, speed)
        if hasattr(self, "manual"):
            self.manual = list(joints)
        return result

    def get_angles(self):
        return getattr(self, "manual", super().get_angles())


class Video(Camera):
    def __init__(self, robot, clock, fruit):
        super().__init__(robot, clock)
        self.fruit = fruit

    def read(self):
        ok, img = super().read()
        if self.fruit:
            img[img[:, :, 1] > 0] = (30, 150, 236)
        return ok, img


def exercise(task, group, argv, fault="", *, expected=None, confirmations=None):
    clock = BatchClock()
    board = Board(fault)
    if argv[0] == "manual":
        board.pose = OBS.copy()
        board.pose[3] = -180.
    view = Mock(enabled=True, last_key="enter")
    view.wait_confirm.return_value = True
    if confirmations is not None:
        view.wait_confirm.side_effect = confirmations
    keys = iter([ord("q"), ord("a"), ord("x")])
    view.show.side_effect = lambda *args: next(keys, 255)
    def camera(index):
        if argv[0] != "manual" and not (group == "08" and "--move" not in argv and argv[0]=="probe"):
            assert board.target and not board.is_moving(), "camera started before arrival"
        board.events.append(("camera",))
        return Video(board, clock, group == "11")
    log = io.StringIO()
    try:
        with ExitStack() as stack, redirect_stdout(log):
            for m in (task, task.common, motion, gripper, grasp):
                stack.enter_context(patch.object(m, "time", clock))
            stack.enter_context(patch.object(task, "MeasureView", return_value=view))
            stack.enter_context(patch.object(task.common, "open_camera", side_effect=camera))
            stack.enter_context(patch.object(cv2, "imshow"))
            stack.enter_context(patch.object(cv2, "waitKey", return_value=ord("q")))
            stack.enter_context(patch.object(cv2, "destroyAllWindows"))
            stack.enter_context(patch.object(task, "_poll_stdin", return_value=None))
            connect = stack.enter_context(patch.object(robot_link, "connect_robot", return_value=board))
            stack.enter_context(patch.object(sys, "argv", [task.__file__, *argv]))
            result = task.main()
            assert result == (int(bool(fault)) if expected is None else expected), (argv, result)
            if expected is not None:
                return board
            if fault in ("later", "descent"):
                assert board.events[-1] == ("stop",)
                assert board.events[-2][0] == "move"
                assert sum(e[0]=="stop" for e in board.events) == 1
                if fault == "descent":
                    assert board.events[-2][1][2] < 120
                    assert not any(e[0]=="grip" and e[2]<120 for e in board.events)
                else:
                    assert sum(e[0]=="move" and e[2]==1 for e in board.events)==1
            elif fault:
                assert [event[0] for event in board.events] == ["move", "stop"], board.events
            elif argv[0] == "export" or (group == "08" and argv == ["probe"]):
                connect.assert_not_called()
            else:
                assert board.closed and not any(e[0] == "stop" for e in board.events)
                if argv[0] == "manual" or (argv[0] == "measure" and group in ("09", "11")):
                    assert any(e[0] == "grip" and e[1] == 1 and e[2] < 120 for e in board.events)
    except BaseException:
        print(log.getvalue()[-1300:])
        raise
    print("PASS", group, *argv, fault, flush=True)


def check_csv_files(folder, group):
    expected = {"raw.csv", "trace.csv"} if group == "10" else {"raw.csv"}
    for run in (folder/"data"/"runs").iterdir():
        names = {p.name for p in run.iterdir()}
        assert not names or names == expected, (group, run, names)
        assert all(p.is_file() for p in run.iterdir())


def run(group, dest, defaults=False):
    src = next(ROOT.glob(group + "_*"))
    folder = dest / src.name
    folder.mkdir()
    for item in [*src.glob("*.py"), src/"calibration.json"]:
        shutil.copy2(item, folder)
    sys.path.insert(0, str(folder))
    sys.modules.pop("common", None)
    sys.modules.pop("offset_place", None)
    task = importlib.import_module(next(p for p in folder.glob("*.py") if p.name != "common.py").stem)
    assert Path(task.common.__file__).parent == folder
    args = {"08":["--heights", "120,150", "--px-list", "40"], "09":[],
            "10":["--modes","0,1","--gains","0.8"], "11":["--offsets","0"]}[group]
    if defaults:
        sys.path.insert(0, str(ROOT / ("console" if (ROOT / "console").is_dir() else "windows")))
        from catalog import ACTIONS
        action = next(a for a in ACTIONS if a.group == group and a.command == "measure")
        exercise(task, group, action.arguments(action.defaults()))
        with open(sorted(folder.glob("data/runs/*/raw.csv"))[-1], encoding="utf-8-sig", newline="") as f:
            rows = list(csv.DictReader(f))
        assert len(rows) == {"08":96,"09":1,"10":20,"11":8}[group], len(rows)
        assert rows and all(row["success"] == "1" for row in rows), [row for row in rows if row["success"] != "1"][:1]
        print(group, len(rows), "successful default trials", flush=True)
        exercise(task, group, ["export"])
        check_csv_files(folder, group)
        return
    exercise(task, group, ["probe"])
    if group == "08":
        exercise(task, group, ["probe", "--move"])
    for fault in ("stuck", "bad_read", "error", "later") + (("descent",) if group in ("09", "11") else ()):
        exercise(task, group, ["measure", "--trials", "1", *args], fault)
    exercise(task, group, ["measure", "--trials", "1", *args])
    if group == "11":
        exercise(task, group, ["manual"])
    with open(sorted(folder.glob("data/runs/*/raw.csv"))[-1], encoding="utf-8-sig", newline="") as f:
        rows = list(csv.DictReader(f))
        assert rows and all(row["success"] == "1" for row in rows), rows[:1]
        print(group, len(rows), "successful trials")
    exercise(task, group, ["export"])
    check_csv_files(folder, group)


if __name__ == "__main__":
    with tempfile.TemporaryDirectory(prefix="08–11 仿真 ") as td:
        for number in [x for x in sys.argv[1:] if x != "--defaults"] or ["08", "09", "10", "11"]:
            run(number, Path(td), "--defaults" in sys.argv)
