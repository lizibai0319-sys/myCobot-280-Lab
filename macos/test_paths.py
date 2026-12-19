"""Test Mac branches with virtual hardware using the available project runtime."""
import os
from pathlib import Path
import queue
import runpy
import sys
import threading
from unittest.mock import Mock, patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "windows"))
import cv2
from serial.tools.list_ports_common import ListPortInfo
import cv2_enumerate_cameras
import launcher
from simulate import FakeCamera
import task_worker as worker


def test_devices():
    name = "/dev/cu.wchusbserialAbC123"
    devices = [ListPortInfo(p) for p in (name, "/dev/cu.usbmodem07", "/dev/tty.usbmodem07",
               "/dev/cu.Bluetooth-Incoming-Port", "/dev/cu.debug-console")]
    with patch.object(launcher, "MAC", True), patch("serial.tools.list_ports.comports",return_value=devices), \
            patch("builtins.input",return_value=name), \
            patch.object(cv2_enumerate_cameras,"enumerate_cameras",return_value=[]) as enum:
        assert {p.device for p in launcher.serial_ports()} == {name, "/dev/cu.usbmodem07"}
        assert launcher.select_port() == name
        launcher.camera_devices()
        enum.assert_called_once_with(cv2.CAP_AVFOUNDATION)
    print("PASS  macOS serial paths, filters and camera enumeration")


def test_cameras():
    scripts = [(launcher.script_path(g, s),"open_camera") for g,s in
               [("06","jog_capture"),("07","probe_detect"),("07","handeye_capture")] +
               [(str(i).zfill(2),"common") for i in range(8,12)]]
    scripts += [(launcher.script_path("05","test_camera"),"probe_device"),
                (next(ROOT.glob("07_*/apriltag_handeye/scripts/grab.py")),"open_cam")]
    for path, func in scripts:
        with patch.object(sys,"path",[str(path.parent),*sys.path]), patch.object(sys,"platform","darwin"), \
                patch.dict(os.environ,MYCOBOT_CAM="4"), patch("time.sleep"), \
                patch.object(cv2,"VideoCapture",side_effect=FakeCamera) as open_camera:
            scope = runpy.run_path(str(path))
            if func == "probe_device":
                assert scope["DEVICES"] == [4]
            scope[func](4)
            open_camera.assert_called_once_with(4, cv2.CAP_AVFOUNDATION)
    print("PASS  AVFoundation camera index in",len(scripts),"scripts")


def test_pipe():
    for chunks in ([b"q", b"\nsto", b"p\n"], [b"q\n",b""]):
        robot = Mock(**{"stop.return_value": 1})
        with patch.object(os,"name","posix"), patch.object(os,"read",side_effect=chunks), \
                patch.object(worker,"active",[robot]), patch.object(worker,"cancel",threading.Event()), \
                patch.object(worker,"events",queue.Queue(1)),patch.object(worker,"armed",threading.Event()):
            worker.armed.set()
            worker.watch()
            assert worker.cancel.is_set() and worker.events.get_nowait()[1] == "q"
            robot.stop.assert_called_once()
    print("PASS  POSIX fragmented commands, stop and disconnect")


if __name__ == "__main__":
    test_devices()
    test_cameras()
    test_pipe()
