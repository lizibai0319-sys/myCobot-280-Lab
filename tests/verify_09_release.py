"""Build the 09 upgrade and check its contents against all three release archives."""
import hashlib
from pathlib import Path
import subprocess
import tempfile
import zipfile

ROOT = Path(__file__).resolve().parents[1]
LAB = "09_传得稳_偏移"
UI = ["catalog.py", "launcher.py", "task_worker.py"]
SCRIPTS = ["common.py", "grip09.py", "motion09.py", "robot_link.py", "offset_place.py"]
OUT = ROOT / "outputs"
PATCH = OUT / "myCobot-09-update-v1.0.1.zip"


def package_patch():
    with zipfile.ZipFile(PATCH, "w", compression=zipfile.ZIP_DEFLATED) as z:
        for name in SCRIPTS:
            z.write(ROOT / LAB / name, f"{PATCH.stem}/{LAB}/{name}")
        for name in UI:
            z.write(ROOT / "windows" / name, f"{PATCH.stem}/ui/{name}")
        z.write(ROOT / "docs/update-09.md", f"{PATCH.stem}/README.md")
    digest = hashlib.sha256(PATCH.read_bytes()).hexdigest()
    PATCH.with_suffix(".sha256").write_text(f"{digest}  {PATCH.name}\n", encoding="ascii")


def check_build(platform):
    ui = "windows" if platform == "Windows-x64" else "console"
    with zipfile.ZipFile(OUT / f"myCobot-{platform}.zip") as z, zipfile.ZipFile(PATCH) as patch:
        assert patch.testzip() is None and len(patch.namelist()) == len(UI) + len(SCRIPTS) + 1
        for folder, names in [(LAB, SCRIPTS), ("ui", UI)]:
            for name in names:
                blob = patch.read(f"{PATCH.stem}/{folder}/{name}")
                suffix = f"/{ui if folder == 'ui' else LAB}/{name}"
                member, = [item for item in z.namelist() if item.endswith(suffix)]
                assert blob == z.read(member), (platform, member)
        print("PASS identical patch sources", platform)


def test_patch():
    with tempfile.TemporaryDirectory(prefix="09 更新 ") as tmp:
        root = Path(tmp)
        (root / "tests").mkdir()
        (root / LAB).mkdir()
        (root / LAB / "data").mkdir()
        data = root / LAB / "data/old.csv"
        data.write_bytes(b"existing trials")
        cal = root / LAB / "calibration.json"
        original = (ROOT / LAB / "calibration.json").read_bytes()
        cal.write_bytes(original)
        with zipfile.ZipFile(PATCH) as z:
            for name in SCRIPTS:
                (root / LAB / name).write_bytes(z.read(f"{PATCH.stem}/{LAB}/{name}"))
        test = root / "tests/test_09.py"
        test.write_bytes((ROOT / "tests/test_09.py").read_bytes())
        subprocess.run([ROOT/"runtime/python.exe", "-B", "-X", "utf8", test], cwd=root, check=True)
        assert cal.read_bytes() == original and data.read_bytes() == b"existing trials"
        print("PASS calibration and data preserved")


if __name__ == "__main__":
    package_patch()
    for target in ("Windows-x64", "macOS-arm64", "macOS-x86_64"):
        check_build(target)
    test_patch()
