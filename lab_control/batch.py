"""One isolated run per acquisition. JSON commits are authoritative, CSV files are exports."""
import contextlib
import csv
import datetime
import json
import math
import os
from pathlib import Path
import re
import tempfile
from contextvars import ContextVar

_current = ContextVar("lab_run", default=None)


def now():
    return datetime.datetime.now().isoformat(timespec="milliseconds")


def options(sub):
    for name in ("manual", "measure"):
        if name in sub.choices:
            sub.choices[name].set_defaults(csv=None, trace_csv=None)
    sub.choices["measure"].add_argument("--resume", metavar="ID", help="明确续跑指定批次，需使用相同参数并重新确认现场")
    export = sub.add_parser("export", help="离线补全本实验已提交的 CSV，不连接设备")
    export.add_argument("--batch", metavar="ID", help="批次编号，默认最近已记录批次")


def output_dir(folder):
    return folder.parent.parent / "runs" / folder.name


def read(path):
    return json.loads(path.read_text(encoding="utf-8"))


def atomic(path, content):
    with tempfile.NamedTemporaryFile(dir=path.parent, delete=False, mode="wb") as tmp:
        try:
            tmp.write(content)
            tmp.flush()
            os.fsync(tmp.fileno())
        except BaseException:
            tmp.close()
            Path(tmp.name).unlink(missing_ok=True)
            raise
    try:
        os.replace(tmp.name, path)
    finally:
        Path(tmp.name).unlink(missing_ok=True)


def put(path, value):
    atomic(path, json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False).encode("utf-8"))


def table(path, fields, rows):
    import io
    stream = io.StringIO(newline="")
    writer = csv.DictWriter(stream, fieldnames=fields)
    writer.writeheader()
    writer.writerows(rows)
    atomic(path, stream.getvalue().encode("utf-8-sig"))


@contextlib.contextmanager
def exclusive(folder):
    with (folder / ".lock").open("a+b") as stream:
        stream.seek(0)
        try:
            if os.name == "nt":
                import msvcrt
                msvcrt.locking(stream.fileno(), msvcrt.LK_NBLCK, 1)
            else:
                import fcntl
                fcntl.flock(stream, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError as exc:
            raise RuntimeError("该批次正在运行，请先等待任务结束") from exc
        yield


def folder_for(root, name):
    if not re.fullmatch(r"[0-9]{8}_[0-9]{6}_[0-9]{6}", name) or not (root/name/"config.json").is_file():
        raise ValueError("找不到指定批次")
    return root / name


def plan_for(group, args, scope):
    if args.cmd == "manual":
        return [("manual",)]
    if group == "08":
        if args.x_image_axis == args.y_image_axis or not 1 <= args.speed <= 100 or not 0 <= args.settle < args.move_timeout:
            raise ValueError("请检查图像轴、速度和停稳参数")
        a, b = scope["parse_float_list"](args.heights), ["X", "Y"]
        pixels = scope["parse_float_list"](args.px_list)
        if not all(math.isfinite(x) and x > 0 for x in pixels) or not (
                0 < args.probe_mm <= 40 and 0 < args.max_step_mm <= 40 and args.min_shift > 0):
            raise ValueError("请检查像素组、最小像素变化、粗测与水平步长")
    elif group == "10":
        a, b = scope["parse_int_list"](args.modes), scope["parse_float_list"](args.gains)
        if any(m not in (0, 1) for m in a) or any(not 0 < g <= 1.5 for g in b):
            raise ValueError("运动模式或增益组无效")
    else:
        a, b = scope["parse_str_list"](args.objects), scope["parse_float_list"](args.offsets)
        if any(not -15 <= x <= 15 for x in b):
            raise ValueError("偏移需在 ±15 mm 内")
    if not a or not b or not 1 <= args.trials <= 100 or max(len(a),len(b)) > 32:
        raise ValueError("请检查分组和试验次数")
    if group == "08" and any(not math.isfinite(h) or h <= 0 or round(h,1) != h or not 60 <= args.table_z+h <= 205 for h in a):
        raise ValueError("请检查高度档位和桌面基准，测量 Z 应为 60–205 mm，高度最多一位小数")
    if group != "08" and any(round(x, 2 if group=="10" else 1) != x for x in b):
        raise ValueError("增益最多两位小数，偏移最多一位小数，以免记录混淆")
    if len(a) != len(set(a)) or len(b) != len(set(b)):
        raise ValueError("分组值重复，请使用每组次数指定重复测量")
    return [(x, y, k) for x in a for y in b for k in range(args.trials)]


class Run:
    def __init__(self, folder, group, scope, args, plan, resume):
        self.folder, self.group, self.scope = folder, group, scope
        self.plan = plan
        self.active = None
        self.records = []
        self.done = set()
        self.trace = []
        self.raw = Path(args.csv).resolve() if args.csv else output_dir(folder)/"raw.csv"
        self.detail = Path(args.trace_csv).resolve() if args.trace_csv else output_dir(folder)/"trace.csv"
        self.early = False
        self.paths = [self.raw] + ([self.detail] if group == "10" else [])
        if self.raw == self.detail:
            raise ValueError("轨迹和主表必须使用不同文件")
        cfg = {"version": 2, "group": group, "parameters": vars(args).copy(),
               "camera": os.environ.get("MYCOBOT_CAMERA_PATH", ""), "plan": plan}
        cfg["parameters"].pop("resume", None)
        cfg = json.loads(json.dumps(cfg, allow_nan=False))
        calib = Path(scope["common"].CALIB_PATH).read_bytes()
        if resume:
            if cfg != read(folder/"config.json") or calib != (folder/"calibration.json").read_bytes():
                raise ValueError("批次参数、设备或标定已改变，未发送动作。请恢复原配置或新建批次")
        for path in self.paths:
            path.parent.mkdir(parents=True, exist_ok=True)
            if path.exists():
                if not resume:
                    raise ValueError(f"文件已存在，请另选新文件或使用续跑：{path}")
                with path.open("r+b"):
                    pass
            with tempfile.NamedTemporaryFile(dir=path.parent):
                pass
        (folder/"records").mkdir(exist_ok=True)
        with tempfile.NamedTemporaryFile(dir=folder/"records"):
            pass
        if not resume:
            atomic(folder/"calibration.json", calib)
            put(folder/"config.json", cfg)
        for path in sorted((folder/"records").glob("*.json")):
            record = read(path)
            if record["trial_id"] != len(self.records)+1 or tuple(record["slot"]) not in plan:
                raise ValueError("批次记录缺失或不匹配，停止续跑，原文件已保留")
            if record["state"] == "started":
                record.update(state="interrupted", end=now(), reason="上次进程中断，未确认完成")
                put(path, record)
            self.records.append(record)
            self.account(record)
        self.early = bool(getattr(args, "stop_on_success", False) and
                          any(str(r.get("row", {}).get("success")) == "1" for r in self.records))
        args.csv, args.trace_csv = str(self.raw), str(self.detail)
        args.run = self
        if resume:
            self.preserve_annotations()
            self.export()
        self.progress("ready")

    def preserve_annotations(self):
        complete = [r for r in self.records if r["state"] == "recorded"]
        if self.group == "10":
            check_existing(self.detail, self.scope["TRACE_FIELDS"],
                           [t for r in complete for t in r["trace"]])
        rows = check_existing(self.raw, self.scope["FIELDS"], [r["row"] for r in complete])
        for rec, row in zip(complete, rows):
            for key in ("damage", "notes"):
                if key in row:
                    rec["row"][key] = row[key]

    def account(self, rec):
        if rec["state"] == "recorded" and (self.group != "08" or int(rec["row"]["success"])):
            self.done.add(tuple(rec["slot"]))

    def pending(self, *prefix):
        return any(key[:len(prefix)] == prefix and key not in self.done for key in self.plan)

    def progress(self, state):
        put(self.folder/"progress.json", dict(state=state, planned=len(self.plan), completed=len(self.done),
            attempts=len(self.records), active=self.active, pending=[k for k in self.plan if k not in self.done],
            updated=now()))

    def save(self):
        put(self.folder/"records"/f"{self.active:08d}.json", self.records[-1])

    def begin(self, *slot):
        if slot not in self.plan or slot in self.done or self.active is not None:
            raise RuntimeError(f"批次试验序号异常 {slot}")
        self.active = len(self.records)+1
        self.trace = []
        self.records.append(dict(trial_id=self.active, slot=slot, state="started", start=now()))
        self.save()
        self.progress("running")
        return self.active

    def checkpoint(self, trace):
        if self.active:
            self.trace = trace
            self.records[-1]["trace"] = trace
            self.save()

    def commit(self, row):
        if row["trial_id"] != self.active:
            raise RuntimeError("试验编号与当前记录不符")
        rec = dict(self.records[-1], state="recorded", row=row, trace=self.trace, end=now())
        put(self.folder/"records"/f"{self.active:08d}.json", rec)
        self.records[-1] = rec
        self.active = None
        self.account(rec)
        self.progress("running")
        self.export()
        print(f"[进度] 已完成 {len(self.done)}/{len(self.plan)} 项，当前记录 #{row['trial_id']}")
        if row.get("failure_mode") == "视觉对中失败":
            raise RuntimeError("视觉对中失败已记录，未下降。检查目标后可续跑剩余项目")

    def export(self):
        complete = [r for r in self.records if r["state"] == "recorded"]
        if complete:
            if self.group == "10":
                table(self.detail, self.scope["TRACE_FIELDS"], (t for r in complete for t in r["trace"]))
            table(self.raw, self.scope["FIELDS"], (r["row"] for r in complete))

    def close(self, reason):
        if self.active is not None:
            self.records[-1].update(state="interrupted", end=now(), reason=reason, trace=self.trace)
            self.save()
            self.active = None
        self.progress("interrupted" if reason else "early" if self.early else
                      "partial" if self.pending() else "complete")
        self.export()
        print(f"[批次] 计划 {len(self.plan)}，已完成 {len(self.done)}，待补 {len(self.plan)-len(self.done)}")
        if self.raw.exists():
            print(f"[原始数据] {self.raw}")
        else:
            print("[未完成] 没有生成试验数据")


def check_existing(path, fields, expected):
    if not path.exists():
        return []
    header, rows = read_rows(path)
    if header != fields or len(rows) > len(expected):
        raise ValueError(f"{path.name} 与原记录不一致，拒绝覆盖")
    for old, original in zip(rows, expected):
        if None in old or any(old[k] is None or (k not in ("damage", "notes")
                and str(original.get(k, "")) != old[k]) for k in fields):
            raise ValueError(f"{path.name} 与原记录不一致，拒绝覆盖")
    return rows


def latest_recorded(root):
    for cfg in sorted(root.glob("*/config.json"), reverse=True):
        params = read(cfg)["parameters"]
        if not params.get("csv") and not params.get("trace_csv"):
            if any(read(p)["state"] == "recorded" for p in (cfg.parent/"records").glob("*.json")):
                return cfg.parent.name
    raise ValueError("本实验还没有已记录的默认批次")


def repair_missing_exports(scope, group, folder):
    """Re-export only committed raw measurements. No device or calibration is required."""
    cfg = read(folder/"config.json")
    params = cfg["parameters"]
    if cfg["group"] != group or params.get("csv") or params.get("trace_csv"):
        raise ValueError("仅支持本实验默认路径的批次，指定路径请用原参数续跑")
    records = [read(p) for p in sorted((folder/"records").glob("*.json"))]
    complete = [r for r in records if r["state"] == "recorded"]
    if not complete:
        raise ValueError("此批次没有已提交的试验")
    dest = output_dir(folder)
    dest.mkdir(parents=True, exist_ok=True)
    tables = [(dest/"raw.csv", scope["FIELDS"], [r["row"] for r in complete])]
    if group == "10":
        tables.insert(0, (dest/"trace.csv", scope["TRACE_FIELDS"], [t for r in complete for t in r["trace"]]))
    missing = []
    for path, fields, expected in tables:
        rows = check_existing(path, fields, expected)
        if not path.exists() or len(rows) < len(expected):
            missing.append((path, fields, rows + expected[len(rows):]))
    for item in missing:
        table(*item)
    print(f"[原始 CSV] {dest}")
    return 0


def execute(scope, group, args, action=None):
    root = Path(scope["DATA_DIR"])/".state"
    try:
        if args.cmd == "export":
            name = args.batch or latest_recorded(root)
            folder = folder_for(root, name)
            with exclusive(folder):
                return repair_missing_exports(scope, group, folder)
        if args.cmd == "analyze":
            # Preserve the original explicitly requested CLI command only.
            args.result_dir = scope["RESULT_DIR"]
            return scope["cmd_analyze"](args)
        if args.cmd not in ("measure", "manual"):
            return action(args)
        if "validate" in scope:
            scope["validate"](args)
        scope["common"].load_calibration()
        plan = plan_for(group, args, scope)
        resume = getattr(args, "resume", None)
        if resume:
            folder = folder_for(root, resume)
        else:
            folder = root / datetime.datetime.now().strftime("%Y%m%d_%H%M%S_%f")
            folder.mkdir(parents=True)
        with exclusive(folder):
            print(f"[批次] {folder.name}")
            run = Run(folder, group, scope, args, plan, resume)
            token = _current.set(run)
            reason = "进程中断"
            try:
                if not run.pending() or run.early:
                    print("[批次] 已完成，仅重新导出，不连接设备")
                    rc = 0
                else:
                    rc = action(args)
                reason = "设备或操作中断" if rc else ""
            except BaseException as exc:
                reason = f"{type(exc).__name__} {exc}"
                raise
            finally:
                _current.reset(token)
                run.close(reason)
            if run.pending() and not run.early:
                print(f"[待补测] 请核对现场后续跑批次 {folder.name}")
                return rc or 2
            return rc
    except (OSError, ValueError, KeyError, IndexError, TypeError, RuntimeError, csv.Error) as exc:
        print(f"[未完成] {exc}", flush=True)
        if isinstance(exc, PermissionError):
            print("请关闭表格软件并检查目录权限。已提交记录可用「恢复 CSV」重新导出。")
        return 1

def condition_label(row):
    obj = row.get("object_type") or "未知"
    return f'{obj} / {row.get("bias_axis","?")} / Z{row.get("grasp_z_cmd","?")} / 保持{row.get("hold_time_s","?")}s'


def read_rows(path):
    """
    读 CSV（兼容 Excel 的 utf-8-sig）。

    参数:
        path —— CSV 路径
    返回:
        (表头列表, 行字典列表)；文件不存在时返回 ([], [])
    """
    if not os.path.exists(path):
        return [], []
    with open(path, "r", encoding="utf-8-sig", newline="") as f:
        reader = csv.DictReader(f)
        fieldnames = list(reader.fieldnames or [])
        rows = list(reader)
    return fieldnames, rows
