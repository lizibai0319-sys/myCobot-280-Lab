"""解压最终 ZIP，在没有系统 Python 路径的环境下做端到端测试，不访问机械臂。"""
import hashlib
import os
from pathlib import Path
import subprocess
import tempfile
import zipfile

ROOT = Path(__file__).resolve().parents[1]


def main():
    """校验离线包、非 ASCII 路径、子进程导入和菜单。"""
    archive = ROOT / "outputs" / "myCobot-Windows-x64.zip"
    with archive.open("rb") as stream:
        assert hashlib.file_digest(stream, "sha256").hexdigest() == archive.with_suffix(".sha256").read_text().split()[0]
    with tempfile.TemporaryDirectory(prefix="机械臂 [离线] ") as td:
        with zipfile.ZipFile(archive) as z:
            for entry in z.namelist():
                assert not any(part in entry for part in (
                    "/.git/", "/.venv/", "__pycache__", "Zone.Identifier", "/.portable-build/",
                    "/portable_data/", "/camera_test.jpg", "/.env", "/outputs/", "/runtime/Lib/bin/")), entry
            z.extractall(td)
        base = Path(td) / "myCobot"
        assert (base / "README.md").read_bytes() == (ROOT / "docs/Windows-x64.md").read_bytes()
        assert (base / "快速开始.txt").read_bytes() == (ROOT / "快速开始.txt").read_bytes()
        env = {k: v for k, v in os.environ.items()
               if not k.upper().startswith(("CONDA", "PYTHON", "PIP_", "MYCOBOT", "VIRTUAL_ENV"))}
        env.update(PATH=os.environ["SystemRoot"] + r"\System32", PYTHONHOME="Z:/invalid",
                   PYTHONPATH="Z:/invalid", MPLCONFIGDIR=td, PIP_NO_INDEX="1",
                   HTTPS_PROXY="http://127.0.0.1:1", HTTP_PROXY="http://127.0.0.1:1")

        def run(args, expected, stdin=""):
            """用外部工作目录调用解压后的启动器，保留诊断信息。"""
            command = f'""{base / "START.cmd"}" {args}"'
            proc = subprocess.run(f'cmd.exe /d /s /c {command}', cwd=td, env=env,
                                  input=stdin, capture_output=True, encoding="utf-8",
                                  errors="replace", timeout=90)
            if proc.returncode or expected not in proc.stdout or "Traceback" in proc.stderr:
                raise RuntimeError(f"{args} failed ({proc.returncode})\n{proc.stdout}\n{proc.stderr}")
            print("PASS", args or "menu", expected, flush=True)

        run("--check", "21/21")
        run("--devices", "相机")
        run("--menu", "便携实验室", "Q\n")
        gui = subprocess.run([str(base/"runtime/pythonw.exe"), "-B", "-X", "utf8", "-u",
                              str(base/"windows/test_gui.py")], cwd=td, env=env,
                             stdin=subprocess.DEVNULL, capture_output=True, encoding="utf8",
                             errors="replace", timeout=150)
        print(gui.stdout, flush=True)
        if gui.returncode or "PASS   拦截超范围输入" not in gui.stdout or "Traceback" in gui.stderr:
            raise RuntimeError(f"GUI test failed ({gui.returncode})\n{gui.stderr}")
        for key in range(17, 21):
            for action in ["probe", "measure", "export"] + (["manual"] if key == 20 else ["inspect", "observe"] if key == 18 else []):
                run(f"{key} {action} --help", "usage:")
        tests = base/"tests"
        tests.mkdir(exist_ok=True)
        for test in ("test_09.py","test_labs.py","test_batches.py"):
            (tests/test).write_bytes((ROOT/"tests"/test).read_bytes())
        for entry in (["test_labs.py","--defaults"],["test_batches.py"]):
            subprocess.run([str(base/"runtime/python.exe"), "-B", "-X", "utf8",
                            str(tests/entry[0]), *entry[1:]], env=env, cwd=td,check=True,timeout=150)
        print("ZIP 与异地解压测试通过。")


if __name__ == "__main__":
    main()

