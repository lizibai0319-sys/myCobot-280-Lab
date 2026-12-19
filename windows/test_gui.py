"""无运动测试，只启动模拟入口及随包样本，不打开设备。"""
import os
import sys
from pathlib import Path
import time

sys.path.insert(0, str(Path(__file__).resolve().parent))
from gui import QApplication, Console, CSS, Qt, ACTIONS
from PySide6.QtTest import QTest
from unittest.mock import Mock, patch


def test_recovery():
    import task_worker as worker
    for case in ("ready","paused","clear_error","moving","bad_stop","drift","cancel","fault","unknown","stop_clears"):
        r=Mock()
        r.is_power_on.return_value=1
        r.is_moving.return_value=int(case=="moving")
        r.get_error_information.side_effect=lambda: (
            0 if case in ("ready","paused","moving","bad_stop","drift","cancel","unknown","stop_clears")
            else (0 if case=="clear_error" and r.clear_error_information.called else 33 if case=="clear_error" else 1))
        r.is_paused.side_effect=lambda: (-1 if case=="unknown" else
            int(case!="ready" and not r.resume.called and not (case=="stop_clears" and r.stop.called)))
        r.get_angles.side_effect=lambda:[1 if case=="drift" and r.stop.called else 0]*6
        r.stop.return_value=int(case!="bad_stop")
        r.resume.return_value=1
        with patch.object(worker,"active",[]), patch.object(worker.time,"sleep",
                side_effect=lambda _:worker.cancel.set() if case=="cancel" else None):
            try:
                worker.clear_pause(r)
                assert case in ("paused","ready","stop_clears","clear_error")
            except (RuntimeError,worker.Cancelled):
                assert case not in ("paused","ready","stop_clears","clear_error")
            finally:
                worker.cancel.clear()
        assert r.resume.call_count==int(case in ("paused","clear_error"))
        assert r.clear_error_information.called==(case=="clear_error")
        assert r.stop.called==(case in ("paused","clear_error","stop_clears","bad_stop","drift","cancel"))
    for error in (1, 16, 19, 255):
        robot = Mock()
        robot.is_power_on.return_value = 1
        robot.is_moving.return_value = robot.is_paused.return_value = 0
        robot.get_angles.return_value = [0]*6
        robot.get_error_information.return_value = error
        try:
            worker.clear_pause(robot, quiet=True)
        except RuntimeError as exc:
            assert "禁止自动清错" in str(exc)
        else:
            raise AssertionError("unsafe auto-recovery")
        robot.clear_error_information.assert_not_called()
        robot.resume.assert_not_called()
    print("PASS   解除暂停与清错 10 种模拟状态，拒绝自动清除限位、碰撞与未知错误")

    from pymycobot import MyCobot280
    from pymycobot.common import ProtocolCode as P
    import simulate
    saved = (MyCobot280.__init__, MyCobot280._mesg, MyCobot280._res, MyCobot280._write,
             sys.stdin.isatty, __import__("builtins").input, time.sleep)
    try:
        board = simulate.VirtualBoard()
        board.paused = 1
        err_state = [33]
        def reply(frame, has_reply, code):
            if code == P.CLEAR_ERROR_INFO:
                err_state[0] = 0
                board.history.append((code, frame[4:-1]))
                return 1
            if code == P.GET_ERROR_INFO:
                board.history.append((code, frame[4:-1]))
                return err_state[0]
            return board.reply(frame, has_reply, code)
        with patch("serial.Serial", return_value=Mock(is_open=True, baudrate=115200)):
            MyCobot280._res = staticmethod(reply)
            MyCobot280._write = lambda *a: None
            move_action = next(a for a in ACTIONS if a.key == "3")
            worker.install_bridge(move_action)
            worker.time.sleep = lambda _: None
            robot = MyCobot280("TEST", 115200)
            assert board.paused == 0 and err_state[0] == 0
            codes = [c for c, _ in board.history]
            assert P.STOP in codes and P.CLEAR_ERROR_INFO in codes and P.RESUME in codes
            assert robot in worker.active
            worker.active.clear()
            board.history.clear()
            board.paused = 1
            err_state[0] = 33
            diag_action = next(a for a in ACTIONS if a.key == "1")
            MyCobot280.__init__, MyCobot280._mesg = saved[0], saved[1]
            worker.install_bridge(diag_action)
            worker.time.sleep = lambda _: None
            MyCobot280("TEST", 115200)
            assert board.paused == 1 and err_state[0] == 33
            assert all(c not in (P.STOP, P.CLEAR_ERROR_INFO, P.RESUME) for c, _ in board.history)
    finally:
        (MyCobot280.__init__, MyCobot280._mesg, MyCobot280._res, MyCobot280._write,
         sys.stdin.isatty, __import__("builtins").input, time.sleep) = saved
        if hasattr(sys.stdin, "read_gui_key"):
            del sys.stdin.read_gui_key
        worker.active.clear()
    print("PASS   任务启动前自动复位与清错（诊断保持只读）")


def wait_for(condition, seconds=15):
    end=time.monotonic()+seconds
    while not condition():
        if time.monotonic() >= end:
            raise TimeoutError("等待界面响应超时")
        QTest.qWait(40)


def main():
    test_recovery()
    app=QApplication([])
    app.setStyle("Fusion")
    app.setStyleSheet(CSS)
    ui=Console()
    ui.setAttribute(Qt.WA_DontShowOnScreen)
    ui.isActiveWindow=lambda: True
    ui.show()
    ui.confirm=lambda text: False
    try:
        ui.ports.addItem("测试端口","TEST")
        ui.ports.setCurrentIndex(ui.ports.count()-1)
        with patch.object(ui,"confirm",return_value=False) as confirm:
            ui.resumeBtn.click()
            confirm.assert_called_once()
            assert ui.process is None
        ui.ports.removeItem(ui.ports.count()-1)
        for i,a in enumerate(ACTIONS):
            ui.select(int(a.group)-1)
            ui.selector.setCurrentIndex(ui.selector.findData(i))
            assert ui.task==a and a.path.is_file()
            argv=a.arguments(a.defaults())
            if a.group>="08":
                sys.path.insert(0,str(a.path.parent))
                module=__import__(a.path.stem)
                module.build_parser().parse_args(argv)
                sys.path.pop(0)
                sys.modules.pop("common",None)
            if a.moving:
                ui.start()
                assert ui.process is None
        print(f"PASS   {len(ACTIONS)} 个操作与参数，实机确认取消",flush=True)
        import json
        import tempfile
        from PySide6.QtWidgets import QPushButton
        with tempfile.TemporaryDirectory() as td:
            a=next(a for a in ACTIONS if a.group=="09" and a.command=="measure")
            folder=Path(td)/"data/.state/20261219_090000_000000"
            folder.mkdir(parents=True)
            p={k.replace("-","_"):v for k,v in a.defaults().items()}
            p.update(cmd="measure",trials=3)
            (folder/"config.json").write_text(json.dumps(dict(parameters=p,group="09")))
            (folder/"progress.json").write_text(json.dumps(dict(state="partial",completed=1,planned=3)))
            with patch("catalog.script_path",return_value=Path(td)/"lab.py"):
                ui.select(8)
                ui.selector.setCurrentIndex(ui.selector.findData(ACTIONS.index(a)))
                ui.runChoice.setCurrentIndex(1)
                assert ui.runChoice.currentData()[0]==folder.name
                assert ui.editors["trials"].text()=="3" and ui.editors["trials"].isReadOnly()
                buttons={b.text():b for b in ui.scroll.widget().findChildren(QPushButton)}
                buttons["正式分组"].click()
                assert ui.editors["trials"].text()=="8" and ui.editors["offsets"].text()=="0,1,3,5"
                assert ui.runChoice.currentData() is None
                buttons["小样试跑"].click()
                assert ui.editors["trials"].text()=="1" and ui.editors["offsets"].text()=="0"
                print("PASS   09 独立批次续跑与分组预设",flush=True)
        for i,a in enumerate(ACTIONS):
            if a.group>"06" and a.command!="sample":
                continue
            ui.select(int(a.group)-1)
            ui.selector.setCurrentIndex(ui.selector.findData(i))
            if a.command=="sample":
                ui.startBtn.click()
            else:
                ui.simBtn.click()
                assert ui.sim
                assert not ui.resumeBtn.isEnabled()
            if a.jog:
                wait_for(lambda:ui.gauges.values is not None or ui.process is None)
                assert ui.process and ui.ready
                if a.group=="06":
                    wait_for(lambda:ui.preview.image is not None)
                QTest.qWait(750)
                ui.jogButtons["q"].click()
                wait_for(lambda:ui.gauges.values[0]==2)
                QTest.keyClick(ui,Qt.Key_A)
                wait_for(lambda:ui.gauges.values[0]==0)
                if a.group=="06":
                    ui.context["c"].click()
                    wait_for(lambda:"[拍照] 已保存" in ui.logbox.toPlainText())
                QTest.keyClick(ui,Qt.Key_Escape)
                wait_for(lambda:ui.process is None)
                assert ui.cancelled
            else:
                wait_for(lambda:ui.process is None)
                assert ui.state.text() in ("模拟通过","任务完成")
                if a.key=="1":
                    assert ui.gauges.values==[0]*6
                if a.key=="2":
                    assert ui.preview.image is not None
            print("PASS  ", a.group,a.title,flush=True)
        ui.resize(980,670)
        ui.select(5)
        ui.editors["speed"].setText("999")
        ui.start(True)
        assert not ui.process and "请检查" in ui.logbox.toPlainText()
        print("PASS   拦截超范围输入",flush=True)
    except Exception:
        print(ui.logbox.toPlainText()[-1300:])
        raise
    finally:
        if ui.process:
            ui.stop()
            wait_for(lambda:ui.process is None)
        ui.close()


if __name__=="__main__":
    main()

