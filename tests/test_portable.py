"""Offline packaging checks. The real native smoke test is opt-in at build time."""

import importlib.util
import json
import os
import stat
import zipfile
from pathlib import Path

import pytest

TOOLS = Path(__file__).resolve().parents[1] / "tools" / "portable"


def _load(name):
    spec = importlib.util.spec_from_file_location(name, TOOLS / (name + ".py"))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


build = _load("build")
verify = _load("verify")


def test_inputs_and_launcher():
    sources = build.sources()
    assert len(sources) == 3
    assert sources[0]["url"].endswith("python-3.14.11-embed-amd64.zip")
    assert sources[1]["url"].endswith("-cp314-cp314-win_amd64.whl")
    assert "cadquery_ocp_proxy-" in sources[2]["url"]
    assert all(len(bytes.fromhex(item["sha256"])) == 32 for item in sources)
    assert build.PTH.splitlines() == [b"python314.zip", b".", b"vendor"]
    launcher = build.launcher("os_mech")
    assert b'"%~dp0runtime\\python.exe" -I -B -X utf8 -m os_mech %*\r\n' in launcher
    assert launcher.endswith(b"exit /b %ERRORLEVEL%\r\n")


@pytest.mark.parametrize(
    "name",
    [
        "/file",
        "dir/../file",
        r"..\escape",
        "C:/file",
        "lib/stream:ads",
        "//server/file",
        "unsafe./file",
        "foo /art",
        "a//file",
        "NUL.txt",
        "com¹.py",
        "dir/lpt2",
        "dir/./file",
        "file\0extra",
    ],
)
def test_windows_target_rejects_ambiguous_members(name):
    with pytest.raises(ValueError, match="Unsafe"):
        build.check_member(zipfile.ZipInfo(name))


def test_unpack_rejects_bad_hash_links_collisions_and_relocation(tmp_path):
    folder = tmp_path / "out"
    source = tmp_path / "unsafe.whl"
    source.write_bytes(b"not a zip")
    with pytest.raises(ValueError, match="SHA-256"):
        build.unpack(source, folder, expected="0" * 64)
    assert not folder.exists()
    link = zipfile.ZipInfo("entry")
    link.external_attr = stat.S_IFLNK << 16
    with zipfile.ZipFile(source, "w") as archive:
        archive.writestr(link, "../target")
    with pytest.raises(ValueError, match="Unsupported"):
        build.unpack(source, folder)
    for names in (["pkg.data/data/file"], ["A", "a"]):
        with zipfile.ZipFile(source, "w") as archive:
            for name in names:
                archive.writestr(name, "")
        with pytest.raises(ValueError, match="Unexpected"):
            build.unpack(source, folder)


def test_bundled_wheel_preserves_metadata_and_refuses_unrelated_packages(tmp_path):
    filename = "os_mech-1.0"
    wheel = tmp_path / f"{filename}-py3-none-any.whl"
    meta = filename + ".dist-info"
    with zipfile.ZipFile(wheel, "w") as archive:
        archive.writestr("os_mech/__main__.py", "")
        archive.writestr(f"{meta}/licenses/LICENSE", "Test text")
        archive.writestr(f"{meta}/METADATA", "Name: os-mech\nVersion: 1.0\n")
        archive.writestr(f"{meta}/WHEEL", "Tag: py3-none-any\nRoot-Is-Purelib: true\n")
    dest = tmp_path / "vendor"
    with pytest.raises(ValueError, match="Inconsistent CLI"):
        build.unpack(wheel, dest, module="os_mech")
    with zipfile.ZipFile(wheel, "a") as archive:
        archive.writestr("os_mech_kit/__main__.py", "")
    source = build.unpack(wheel, dest, module="os_mech")
    assert (dest / "os_mech_kit" / "__main__.py").is_file()
    assert source["version"] == "1.0" and source["sha256"] == build.digest(wheel)
    assert (dest / meta / "licenses" / "LICENSE").read_bytes() == b"Test text"
    with zipfile.ZipFile(wheel, "a") as archive:
        archive.writestr("other_module/__init__.py", "")
    with pytest.raises(ValueError, match="Unexpected"):
        build.unpack(wheel, tmp_path / "other", module="os_mech")
    assert not (tmp_path / "other" / "other_module").exists()


def test_reproducible_payload_and_verifier(tmp_path):
    archives = []
    for i, folder in enumerate(("one", "中文 two")):
        root = tmp_path / folder
        (root / "runtime").mkdir(parents=True)
        file = root / "runtime" / "LICENSE.txt"
        file.write_bytes(b"license")
        os.utime(file, (1700000000 + 100 * i,) * 2)
        archive = tmp_path / (folder + ".zip")
        checksum = build.pack(root, archive, {"schema": "os-mech/portable/1"})
        assert checksum == build.digest(archive)
        archives.append(archive.read_bytes())
    assert archives[0] == archives[1]
    moved = tmp_path / "relocated"
    build.unpack(archive, moved, expected=checksum)
    manifest = verify.inventory(moved)
    assert manifest["files"] == {"runtime/LICENSE.txt": build.digest(file)}
    assert str(tmp_path) not in json.dumps(manifest)
    extra = moved / "runtime" / "unexpected.py"
    extra.write_bytes(b"")
    with pytest.raises(ValueError, match="Unlisted"):
        verify.inventory(moved)
    (root / "runtime" / "LICENSE.txt").write_bytes(b"changed")
    with pytest.raises(ValueError, match="Bad file"):
        verify.inventory(root)
