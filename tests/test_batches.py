"""Fault injection and history replay. No connected serial ports or cameras."""
from contextlib import redirect_stdout
import importlib
import io
from pathlib import Path
import shutil
import sys
import tempfile
import unittest
from unittest.mock import patch, Mock

sys.path.insert(0, str(Path(__file__).resolve().parent))
from test_labs import ROOT, Board, BatchClock, exercise, OBS
from lab_control import batch, gripper, robot_link, vision, motion
sys.path.insert(0, str(ROOT / ("console" if (ROOT / "console").is_dir() else "windows")))
import task_worker


def rows_from(path):
    return batch.read_rows(path)[1]


class Tests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory(prefix="实验 [离线] ")
        self.addCleanup(temp.cleanup)
        self.dest = Path(temp.name)

    def lab(self, group):
        folder = next(ROOT.glob(group+"_*"))
        tmp = self.dest/folder.name
        tmp.mkdir()
        for p in [*folder.glob("*.py"), folder/"calibration.json"]:
            shutil.copy2(p,tmp)
        module = next(p.stem for p in tmp.glob("*.py") if p.name!="common.py")
        sys.modules.pop("common",None)
        sys.modules.pop(module,None)
        with patch.object(sys, "path", [str(tmp),*sys.path]):
            task = importlib.import_module(module)
        self.root = tmp/"data"/".state"
        return task

    def last(self):
        return sorted(self.root.iterdir())[-1]

    def test_recovery_and_cancel(self):
        for code in (1,16,19,33,255):
            r = Board()
            r.is_paused = lambda:1
            r.get_error_information = lambda: code if r.events else 0
            r.clear_error_information = Mock()
            r.resume = Mock()
            with patch.object(robot_link, "time", BatchClock()), self.assertRaises(RuntimeError):
                robot_link.recover_stationary(r, quiet=True)
            r.resume.assert_not_called()
            r.clear_error_information.assert_not_called()
        r = Board()
        r.stop=Mock(side_effect=[-1,0,1])
        with patch.object(task_worker,"cancel") as flag, patch("time.sleep",side_effect=task_worker.Cancelled):
            flag.is_set.return_value=True
            self.assertEqual(task_worker.stop_robot(r,delay=.001),1)
            robot_link.stop_robot(r)
            self.assertEqual(r.stop.call_count,3)
            r._stop_confirmed=False
            r.stop=Mock(return_value=-1)
            with redirect_stdout(io.StringIO()) as out:
                self.assertEqual(task_worker.stop_robot(r,delay=.001),-1)
            self.assertIn("停止未确认",out.getvalue())

    def test_vision_and_gripper(self):
        clock=BatchClock()
        for seq, stable in [([100,180,250,120,341],False),([None,None,340,341,342],True)]:
            common=Mock()
            common.grab_frame.side_effect=seq
            buf=io.StringIO()
            with redirect_stdout(buf):
                _,det=vision.stable_capture(None,common,lambda x: dict(u=x,v=269) if x else None,clock,0,.1,5,3)
            self.assertEqual(det is not None,stable)
            if not stable:
                self.assertIn("抖动",buf.getvalue())
            else:
                self.assertEqual(det["stable_u_px"],2.0)
                self.assertEqual(det["stable_tries"],5)
        common=Mock()
        common.grab_frame.side_effect=[300,305,310,340,343,345]
        with redirect_stdout(io.StringIO()):
            _,det=vision.stable_capture(None,common,lambda x: dict(u=x,v=269),clock,0,.1,12,6.0)
        self.assertIsNotNone(det)
        self.assertEqual(det["stable_u_px"],5.0)
        self.assertEqual(det["stable_tries"],6)
        from types import SimpleNamespace
        args=SimpleNamespace(base_x=220.0,base_y=0.0,obs_z=190.0,rx=180.0,ry=0.0,rz=45.0,probe_mm=8.0)
        poses=iter([[228.0,0.0,190.0,180.0,0.0,45.0],[220.0,0.0,190.0,180.0,0.0,45.0],
                    [220.0,8.0,190.0,180.0,0.0,45.0],[220.0,0.0,190.0,180.0,0.0,45.0]])
        dets=iter([(None,dict(u=300.0,v=250.0)),(None,dict(u=300.0,v=270.0)),
                   (None,dict(u=300.0,v=250.0)),(None,dict(u=340.0,v=250.0))])
        buf=io.StringIO()
        with patch.object(motion,"verify_observation",side_effect=[[220.0,0.0,190.0,180.0,0.0,45.0],[220.0,0.0,190.0,180.0,0.0,45.0]]), \
                patch.object(motion,"move_to",side_effect=lambda *a,**k: next(poses)), \
                redirect_stdout(buf):
            scale=vision.calibrate_view(Mock(),None,args,None,lambda cap: next(dets))
        self.assertAlmostEqual(scale["ratio"],2.0)
        self.assertIn("不中止实验",buf.getvalue())
        r=Mock()
        with patch.object(gripper,"time",clock):
            r.get_gripper_value.side_effect=[84,83,68,50,28,2,2,2,2]
            self.assertEqual(gripper._read_settled_gripper(r),2)
            r.get_gripper_value.side_effect=list(range(90,25,-5))
            with self.assertRaisesRegex(RuntimeError,"持续变化"):
                gripper._read_settled_gripper(r)
        cfg=batch.read(next(ROOT.glob("09*/calibration.json")))
        cfg.pop("handeye")
        batch.put(self.dest/"bad.json",cfg)
        with self.assertRaisesRegex(ValueError,"手眼"):
            vision.calibration(self.dest/"bad.json",True)

    def test_08_skip_and_resume(self):
        task=self.lab("08")
        args=["measure","--heights","120,150","--trials","1"]
        exercise(task,"08",args,expected=2,confirmations=[False,False])
        self.assertFalse((batch.output_dir(self.last())/"raw.csv").exists())
        exercise(task,"08",args,expected=2,confirmations=[True,False])
        run=self.last()
        self.assertEqual(batch.read(run/"progress.json")["completed"],2)
        exercise(task,"08",args+["--resume",run.name],expected=0,confirmations=[True])
        rows=rows_from(batch.output_dir(run)/"raw.csv")
        self.assertEqual(len(rows),4)
        self.assertEqual(len({(r["height_z"],r["axis"]) for r in rows}),4)
        self.assertEqual(batch.read(run/"progress.json")["pending"],[])
        self.assertEqual([p.name for p in batch.output_dir(run).iterdir()], ["raw.csv"])
        with patch.object(robot_link,"connect_robot",side_effect=AssertionError("unexpected device")):
            with patch.object(sys,"argv",["test", *args,"--resume",run.name]), redirect_stdout(io.StringIO()):
                self.assertEqual(task.main(),0)
            with patch.object(sys,"argv",["test", *args,"--speed","15","--resume",run.name]):
                self.assertEqual(task.main(),1)

    def test_09_formal(self):
        task=self.lab("09")
        exercise(task,"09",["measure","--offsets","0,1,3,5","--trials","8"])
        run=self.last()
        self.assertEqual(len(rows_from(batch.output_dir(run)/"raw.csv")),32)
        self.assertEqual([p.name for p in batch.output_dir(run).iterdir()], ["raw.csv"])

    def test_10_not_converged(self):
        task=self.lab("10")
        args=["measure","--modes","1","--gains","0.4","--trials","1","--align-iters","20"]
        orig=task.capture_green
        def frozen(cap):
            frame,det=orig(cap)
            run=batch._current.get()
            if run.active:
                det.update(u=350,v=280)
            return frame,det
        with patch.object(task,"capture_green",frozen):
            exercise(task,"10",args)
        run=self.last()
        row,=rows_from(batch.output_dir(run)/"raw.csv")
        self.assertEqual((row["failure_mode"],row["iterations"],row["moves"]),("未收敛","20","19"))
        trace=rows_from(batch.output_dir(run)/"trace.csv")
        self.assertEqual(len(trace),20)
        self.assertFalse(trace[-1]["cmd_dx"])
        batch.table(batch.output_dir(run)/"trace.csv",task.TRACE_FIELDS,trace[:-1])
        exercise(task,"10",["export","--batch",run.name])
        self.assertEqual(rows_from(batch.output_dir(run)/"trace.csv"),trace)

    def test_10_locked_export(self):
        task=self.lab("10")
        args=["measure","--modes","1","--gains","0.8","--trials","1"]
        table=batch.table
        def locked(path,*a):
            if path.name=="raw.csv":
                raise PermissionError("locked")
            table(path,*a)
        with patch.object(batch,"table",locked):
            exercise(task,"10",args,expected=1)
        run=self.last()
        self.assertFalse((batch.output_dir(run)/"raw.csv").exists())
        self.assertEqual(batch.read(run/"records/00000001.json")["state"],"recorded")
        exercise(task,"10",["export","--batch",run.name])
        self.assertTrue(rows_from(batch.output_dir(run)/"trace.csv"))
        self.assertEqual(len(rows_from(batch.output_dir(run)/"raw.csv")),1)

    def test_10_preserve_modified_trace(self):
        task=self.lab("10")
        args=["measure","--modes","1","--gains","0.8","--trials","1"]
        exercise(task,"10",args)
        run=self.last()
        trace=batch.output_dir(run)/"trace.csv"
        trace.write_bytes(b"changed header")
        for cmd in (["export","--batch",run.name],args+["--resume",run.name]):
            board=exercise(task,"10",cmd,expected=1)
            self.assertEqual(board.events,[])
            self.assertEqual(trace.read_bytes(),b"changed header")

    def test_11_alignment_failure(self):
        task=self.lab("11")
        with patch.object(task,"align_over_object",return_value=None):
            board=exercise(task,"11",["measure","--trials","2"],expected=1)
        run=self.last()
        self.assertTrue(all(e[1][2]>=180 for e in board.events if e[0]=="move"))
        row,=rows_from(batch.output_dir(run)/"raw.csv")
        self.assertEqual(row["failure_mode"],"视觉对中失败")
        self.assertEqual(len(batch.read(run/"progress.json")["pending"]),1)

    def test_unconfirmed_micro_step(self):
        board=Board()
        board.pose=OBS.copy()
        board.is_in_position=Mock(return_value=0)
        with patch.object(motion,"time",BatchClock()), self.assertRaisesRegex(RuntimeError,"不重发"):
            motion.wait_arrival(board,[221.,*OBS[1:]],OBS,None,True,5,.4,4,3,"视觉微调",True,True)
        board.is_in_position.assert_called_once()
        # Ordinary movement with identical geometry still requires measured displacement.
        board.is_in_position.reset_mock()
        with patch.object(motion,"time",BatchClock()), self.assertRaisesRegex(RuntimeError,"未检测到位移"):
            motion.wait_arrival(board,[221.,*OBS[1:]],OBS,None,True,5,.4,4,3,"普通运动",True)
        board.is_in_position.assert_not_called()

    def test_history(self):
        total=0
        for group,name in [("08","scale_k.csv"),("10","gain_converge_trace.csv")]:
            path=next(ROOT.glob(group+"*/data/"+name),None)
            if path is None:
                self.skipTest("No local historical data")
            for r in rows_from(path):
                initial=OBS.copy()
                target=initial.copy()
                actual=initial.copy()
                if group=="08":
                    if not r["delta_x"]:
                        continue
                    target["XY".index(r["axis"])]+=float(r["step_mm"])
                    actual[0]+=float(r["delta_x"])
                    actual[1]+=float(r["delta_y"])
                else:
                    if not r["actual_x"]:
                        continue
                    for i,k in enumerate(("x","y")):
                        initial[i]=float(r["target_"+k])-float(r["cmd_d"+k])
                        target[i]=float(r["target_"+k])
                        actual[i]=float(r["actual_"+k])
                board=Board()
                board.pose=actual
                board.is_in_position=Mock(return_value=1)
                with patch.object(motion,"time",BatchClock()),redirect_stdout(io.StringIO()):
                    measured=motion.wait_arrival(board,target,initial,None,True,5,.4,
                                                  motion.VISION_XY_TOL,3,"历史终点",True,visual_step=group=="10")
                self.assertEqual(measured,actual)
                total+=1
        print("Historical XY endpoints, synthetic stable Z and attitude",total)
        self.assertGreater(total,0)


if __name__=="__main__":
    unittest.main(verbosity=2)
