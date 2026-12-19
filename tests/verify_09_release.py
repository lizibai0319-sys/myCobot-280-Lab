"""Build the 08–11 upgrade and check its contents against all three release archives."""
import hashlib
from pathlib import Path
import subprocess
import tempfile
import zipfile

ROOT = Path(__file__).resolve().parents[1]
LABS = {next(ROOT.glob(prefix + "_*")).name: [script, "common.py"] for prefix, script in (
    ("08", "scale_k.py"), ("09", "offset_place.py"),
    ("10", "gain_converge.py"), ("11", "grasp_kumquat.py"),
)}
UI = ["catalog.py", "launcher.py", "task_worker.py", "gui.py"]
SOURCES = {**LABS, "lab_control": ["__init__.py", "motion.py", "robot_link.py", "gripper.py", "grasp.py", "vision.py", "batch.py"],
           "ui": UI}
OUT = ROOT / "outputs"
PATCH = OUT / "myCobot-08-11-update-v1.1.0.zip"


def package_patch():
    with zipfile.ZipFile(PATCH, "w", compression=zipfile.ZIP_DEFLATED) as z:
        for folder, names in SOURCES.items():
            source = ROOT / ("windows" if folder == "ui" else folder)
            for name in names:
                z.write(source / name, f"{PATCH.stem}/{folder}/{name}")
        for number in ("08","09","10"):
            z.write(ROOT / f"docs/lab-{number}.md", f"{PATCH.stem}/docs/lab-{number}.md")
        z.write(ROOT / "docs/update-09.md", f"{PATCH.stem}/README.md")
    digest = hashlib.sha256(PATCH.read_bytes()).hexdigest()
    PATCH.with_suffix(".sha256").write_text(f"{digest}  {PATCH.name}\n", encoding="ascii", newline="\n")


def check_build(platform):
    ui = "windows" if platform == "Windows-x64" else "console"
    with zipfile.ZipFile(OUT / f"myCobot-{platform}.zip") as z, zipfile.ZipFile(PATCH) as patch:
        assert patch.testzip() is None and len(patch.namelist()) == sum(map(len, SOURCES.values())) + 4
        for folder, names in SOURCES.items():
            for name in names:
                blob = patch.read(f"{PATCH.stem}/{folder}/{name}")
                suffix = f"/{ui if folder == 'ui' else folder}/{name}"
                member, = [item for item in z.namelist() if item.endswith(suffix)]
                assert blob == z.read(member), (platform, member)
        print("PASS identical patch sources", platform)


def test_patch():
    with tempfile.TemporaryDirectory(prefix="08–11 更新 ") as tmp:
        root = Path(tmp)
        (root / "tests").mkdir()
        preserved = {}
        for lab in LABS:
            (root / lab / "data").mkdir(parents=True)
            preserved[root / lab / "data/old.csv"] = b"existing trials"
            preserved[root / lab / "calibration.json"] = (ROOT / lab / "calibration.json").read_bytes()
        for file, blob in preserved.items():
            file.write_bytes(blob)
        with zipfile.ZipFile(PATCH) as z:
            for folder, names in SOURCES.items():
                target = root / ("windows" if folder == "ui" else folder)
                target.mkdir(exist_ok=True)
                for name in names:
                    (target/name).write_bytes(z.read(f"{PATCH.stem}/{folder}/{name}"))
        for script in ["test_09.py", "test_labs.py", "test_09_worker.py"]:
            test = root / "tests" / script
            test.write_bytes((ROOT / "tests" / script).read_bytes())
            subprocess.run([ROOT/"runtime/python.exe", "-B", "-X", "utf8", test], cwd=root, check=True)
        assert all(file.read_bytes() == blob for file, blob in preserved.items())
        print("PASS calibration and data preserved")


if __name__ == "__main__":
    package_patch()
    for target in ("Windows-x64", "macOS-arm64", "macOS-x86_64"):
        check_build(target)
    test_patch()
