"""Cross-check the released ZIP without running macOS binaries on the build host."""
import ast
from email.parser import BytesParser
from pathlib import Path
import shutil
import struct
import subprocess
import sys
import tarfile
import tempfile
from zipfile import ZipFile

from packaging import tags
from packaging.requirements import Requirement
from packaging.specifiers import SpecifierSet
from packaging.utils import canonicalize_name, parse_wheel_filename

sys.path.insert(0, str(Path(__file__).resolve().parent))
from package import ROOT, TARGETS, digest


def verify_binary(header, arch, name):
    cpu = {"arm64": 0x100000C, "x86_64": 0x1000007}[arch]
    magic, count = struct.unpack_from(">II", header)
    if magic in (0xCAFEBABE, 0xCAFEBABF):
        stride = 20 if magic == 0xCAFEBABE else 32
        assert cpu in [struct.unpack_from(">I",header,8+i*stride)[0] for i in range(count)], name
    else:
        assert struct.unpack_from("<II", header) == (0xFEEDFACF, cpu), name


def check_wheels(mac, arch, version):
    py = tuple(map(int,version.split(".")[:2]))
    abi = "cp%d%d" % py
    platforms = list(tags.mac_platforms((13,0),arch))
    supported = set(tags.cpython_tags(py,abis=[abi],platforms=platforms))
    supported.update(tags.compatible_tags(py,abi,platforms))
    env = dict(sys_platform="darwin",platform_system="Darwin",os_name="posix",
               platform_machine=arch,python_version="%d.%d" % py,python_full_version=version,extra="")
    locked = dict(line.split(" --hash=sha256:") for line in
                  (mac / "requirements.lock").read_text().splitlines())
    installed, requires, binaries = {}, [], []
    for path in (mac / "wheels").glob("*.whl"):
        name,v,_,wheel_tags = parse_wheel_filename(path.name)
        assert supported.intersection(wheel_tags), path
        assert digest(path) == locked.pop(f"{name}=={v}"), path
        installed[name] = v
        with ZipFile(path) as w:
            metadata, = [k for k in w.namelist() if k.endswith(".dist-info/METADATA")]
            md = BytesParser().parsebytes(w.read(metadata))
            assert version in SpecifierSet(md.get("Requires-Python","")), path
            requires.extend(Requirement(s) for s in md.get_all("Requires-Dist",[]))
            for f in w.namelist():
                if f.endswith((".so",".dylib")) or (".framework/" in f and
                        f.endswith("/" + Path(f.split(".framework/")[0]).name)):
                    with w.open(f) as src:
                        verify_binary(src.read(1024),arch,f)
                    binaries.append(f)
    assert not locked, locked
    for req in requires:
        if not req.marker or req.marker.evaluate(env):
            assert installed[canonicalize_name(req.name)] in req.specifier, req
    for name in ("libqcocoa.dylib","cv2.abi3.so","QtWidgets.abi3.so"):
        assert any(f.endswith("/"+name) for f in binaries), name
    print("PASS", arch, len(installed), "wheels,",len(binaries),"native binaries and dependency closure")


def test(arch):
    version,_,sha = TARGETS[arch]
    archive = ROOT / "outputs" / f"myCobot-macOS-{arch}.zip"
    assert digest(archive) == archive.with_suffix(".sha256").read_text().split()[0]
    with tempfile.TemporaryDirectory(prefix="实验 [Mac] ") as folder:
        base = Path(folder) / archive.stem
        mac = base / "macos"
        with ZipFile(archive) as z:
            assert len({s.casefold() for s in z.namelist()}) == len(z.namelist())
            for item in z.infolist():
                name = item.filename
                assert name.startswith(archive.stem + "/")
                assert not any(s in name for s in ("/windows/",".exe",".cmd",".ps1","__pycache__",
                               "Zone.Identifier","/portable_data/","/outputs/","/runtime/","/.venv/")),name
                if name.endswith((".command",".sh")):
                    assert item.external_attr >> 16 & 0o111 and b"\r" not in z.read(item)
                if name.endswith(".py"):
                    ast.parse(z.read(item), filename=name, feature_version=tuple(map(int,version.split(".")[:2])))
            z.extractall(folder)
        assert (mac / "target").read_text().strip() == arch
        assert (base / "README.md").read_bytes() == (ROOT / "docs" / f"macOS-{arch}.md").read_bytes()
        guide = (base / "快速开始.txt").read_text(encoding="utf-8")
        assert version in guide and TARGETS[arch][1] in guide and "@CHIP@" not in guide
        assert digest(mac / "python.tar.gz") == sha == (mac / "python.sha256").read_text().split()[0]
        with tarfile.open(mac / "python.tar.gz") as t:
            exe = t.getmember("python/bin/python3")
            assert exe.mode & 0o111
            verify_binary(t.extractfile(exe).read(1024),arch,exe.name)
            assert any(p.endswith("site-packages/pip/__main__.py") for p in t.getnames())
        check_wheels(mac,arch,version)
        bash = shutil.which("bash")
        git_bash = Path("C:/Program Files/Git/bin/bash.exe")
        if git_bash.exists():
            bash = str(git_bash)
        for filename in ("START.command","MENU.command","CHECK.command","macos/run.sh"):
            subprocess.run([bash,"-n",filename],cwd=base,check=True)
        if sys.platform == "win32":
            # Shared code only. Native launch is covered on the Mac by CHECK.command.
            for program in (["launcher.py","--check"],["simulate.py"],
                            ["../tests/test_labs.py", "--defaults"], ["../tests/test_batches.py"]):
                subprocess.run([ROOT/"runtime/python.exe","-B","-X","utf8",base/"console"/program[0],
                                *program[1:]],cwd=folder,check=True,timeout=120)
        print("PASS",arch,"ZIP, Python, executable modes and scripts")


if __name__ == "__main__":
    for target in sys.argv[1:] or TARGETS:
        test(target)
