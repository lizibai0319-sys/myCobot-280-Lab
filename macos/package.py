"""Build one offline macOS archive on any host with Git and Python 3.11+."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
from urllib.request import urlopen
from zipfile import ZipFile, ZipInfo, ZIP_DEFLATED, ZIP_STORED

ROOT = Path(__file__).resolve().parents[1]
MAC = ROOT / "macos"
TARGETS = {
    "arm64": ("3.12.16", "Apple Silicon", "608715a9847420a9928bdf8d2fb8138b85fdd688880a5f957c25513160597255"),
    "x86_64": ("3.11.18", "Intel", "56b1ed9e7e9a6b70e827026058a0fdba5bbaab843df22d0da376a05a99feea15"),
}


def digest(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def fetch(path, url, sha):
    path.parent.mkdir(exist_ok=True, parents=True)
    if not path.exists() or digest(path) != sha:
        with urlopen(url, timeout=180) as stream:
            data = stream.read()
        if hashlib.sha256(data).hexdigest() != sha:
            raise ValueError(f"SHA256 mismatch: {path}")
        path.write_bytes(data)
    return path


def assets(arch):
    version, _, sha = TARGETS[arch]
    cache = ROOT / ".portable-build" / ("mac" if arch == "arm64" else "intel")
    url = ("https://github.com/astral-sh/python-build-standalone/releases/download/20261215/"
           f"cpython-{version}%2B20261215-{arch}-apple-darwin-install_only_stripped.tar.gz")
    yield "macos/python.tar.gz", fetch(cache / "python.tar.gz", url, sha)
    wheels = cache / "wheels"
    available = {digest(p): p for p in wheels.glob("*.whl")}
    lock = MAC / f"{arch}.lock"
    yield "macos/requirements.lock", lock
    for line in lock.read_text(encoding="ascii").splitlines():
        spec, sha = line.split(" --hash=sha256:")
        path = available.get(sha)
        if path is None:
            name, version = spec.split("==")
            with urlopen(f"https://pypi.org/pypi/{name}/{version}/json", timeout=60) as response:
                files = json.load(response)["urls"]
            item, = [f for f in files if f["digests"]["sha256"] == sha]
            path = fetch(wheels / Path(item["filename"]).name, item["url"], sha)
        yield "macos/wheels/" + path.name, path


def sources():
    tracked = subprocess.check_output(["git","ls-files","-z"],cwd=ROOT).decode("utf-8")
    paths = {p for p in tracked.split("\0") if p[:2].isdigit() and not {"data","result"}.intersection(Path(p).parts)}
    paths.update(("lab_control/__init__.py", "lab_control/robot_link.py", "lab_control/motion.py",
        "lab_control/gripper.py", "lab_control/grasp.py", "lab_control/batch.py",
        "lab_control/vision.py", "docs/update-09.md",
        "tests/test_09.py", "tests/test_labs.py", "tests/test_batches.py",
        "docs/lab-08.md", "docs/lab-09.md", "docs/lab-10.md",
        "03_仅机械臂_进阶/motion_checks.py", "demo_arrival.py", "START.command",
                  "MENU.command", "CHECK.command", "macos/run.sh"))
    for name in sorted(paths):
        if any(part in name for part in ("Zone.Identifier", "__pycache__", "portable_data/", "/build/")):
            raise ValueError(name)
        yield name, ROOT / name
    for name in ("gui", "catalog", "launcher", "task_worker", "simulate", "test_gui"):
        yield f"console/{name}.py", ROOT / "windows" / f"{name}.py"


def build(arch):
    version, label, sha = TARGETS[arch]
    base = "myCobot-macOS-" + arch
    output = ROOT / "outputs" / (base + ".zip")
    output.parent.mkdir(exist_ok=True)
    temp = output.with_suffix(".zip.tmp")
    with ZipFile(temp, "w") as z:
        def write(name, data):
            entry = ZipInfo(base + "/" + name)
            entry.create_system = 3
            executable = name.endswith((".command", ".sh"))
            entry.external_attr = (0o100755 if executable else 0o100644) << 16
            if executable or name.endswith(".lock"):
                data = data.replace(b"\r\n", b"\n")
            method = ZIP_STORED if name.endswith((".gz",".whl")) else ZIP_DEFLATED
            z.writestr(entry, data, compress_type=method)

        write("macos/target", (arch + "\n").encode())
        write("README.md", (ROOT / "docs" / f"macOS-{arch}.md").read_bytes())
        write("macos/python.sha256", f"{sha}  macos/python.tar.gz\n".encode())
        guide = (MAC / "快速开始.txt").read_text(encoding="utf-8")
        write("快速开始.txt", guide.replace("@CHIP@",label).replace("@PY@",version).encode())
        for files in (sources(), assets(arch)):
            for name, path in files:
                if path.is_symlink() or not path.resolve().is_relative_to(ROOT):
                    raise ValueError(path)
                write(name, path.read_bytes())
    with ZipFile(temp) as z:
        if bad := z.testzip():
            raise ValueError(bad)
    temp.replace(output)
    sha = digest(output)
    output.with_suffix(".sha256").write_text(f"{sha}  {output.name}\n", encoding="ascii", newline="\n")
    print(f"{output.name}  {output.stat().st_size / 2**20:.1f} MiB  {sha}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("arch", choices=TARGETS)
    build(parser.parse_args().arch)
