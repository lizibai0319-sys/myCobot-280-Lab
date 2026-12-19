"""从仓库工作树和已验证的 runtime 制作离线包。需 Git，仅打包机使用。"""
import hashlib
from pathlib import Path
import subprocess
import sys
from zipfile import ZipFile, ZIP_DEFLATED

ROOT = Path(__file__).resolve().parents[1]


def release_files():
    """保留仓库内实验和样本，忽略开发机的 .venv、用户采集结果与缓存。"""
    tracked = subprocess.check_output(["git", "ls-files", "-z"], cwd=ROOT).decode("utf-8")
    files = {ROOT / s for s in tracked.split("\0") if s and s[:2].isdigit() and not {"data","result"}.intersection(Path(s).parts)}
    files.update(ROOT / name for name in (
        "START.cmd", "快速开始.txt", "docs/Windows-x64.md", "setup_env_win.ps1", "setup_env_linux.sh",
        "MENU.cmd", "windows/launcher.py", "windows/prepare.ps1", "windows/requirements.lock",
        "windows/catalog.py", "windows/gui.py", "windows/task_worker.py", "windows/simulate.py",
        "windows/test_gui.py", "demo_arrival.py",
        "lab_control/__init__.py", "lab_control/robot_link.py", "lab_control/motion.py",
        "lab_control/gripper.py", "lab_control/grasp.py", "lab_control/batch.py",
        "lab_control/vision.py", "docs/update-09.md",
        "docs/lab-08.md", "docs/lab-09.md", "docs/lab-10.md",
        "03_仅机械臂_进阶/motion_checks.py",
    ))
    for folder in (ROOT / "runtime", ROOT / "windows" / "drivers"):
        files.update(p for p in folder.rglob("*") if p.is_file())
    for path in sorted(files):
        rel = path.relative_to(ROOT)
        # pip-generated utility launchers contain absolute interpreter paths.
        if rel.parts[:3] == ("runtime", "Lib", "bin") and path.suffix.lower() == ".exe":
            continue
        if "__pycache__" in rel.parts or path.suffix.lower() in (".pyc", ".pyo", ".whl"):
            continue
        if path.is_symlink() or not path.resolve().is_relative_to(ROOT):
            raise ValueError(f"不能打包外部链接 {path}")
        name = "README.md" if rel.as_posix() == "docs/Windows-x64.md" else rel.as_posix()
        yield path, "myCobot/" + name


def main():
    """打包前后分别执行自检和 ZIP 校验。"""
    subprocess.run([str(ROOT / "runtime/python.exe"), "-B", "-X", "utf8",
                    str(ROOT / "windows/launcher.py"), "--check"], check=True)
    output = ROOT / "outputs" / "myCobot-Windows-x64.zip"
    output.parent.mkdir(exist_ok=True)
    stage = output.with_suffix(".zip.tmp")
    with ZipFile(stage, "w", compression=ZIP_DEFLATED, compresslevel=5) as archive:
        for path, name in release_files():
            archive.write(path, name)
    with ZipFile(stage) as archive:
        bad = archive.testzip()
        if bad:
            sys.exit(f"ZIP 校验失败 {bad}")
        print(f"{len(archive.namelist())} 个文件")
    stage.replace(output)
    with output.open("rb") as stream:
        digest = hashlib.file_digest(stream, "sha256").hexdigest()
    output.with_suffix(".sha256").write_text(f"{digest}  {output.name}\n", encoding="ascii", newline="\n")
    print(f"{output}  {output.stat().st_size / 2**20:.1f} MiB\n{digest}")


if __name__ == "__main__":
    main()

