"""Assemble a local, relocatable Windows x64 package from verified offline inputs."""

from __future__ import annotations

import argparse
import hashlib
import io
import json
import os
import re
import shutil
import stat
import subprocess
import sys
import tempfile
import tomllib
import zipfile
from email.parser import BytesHeaderParser
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
PYTHON = {
    "url": "https://www.python.org/ftp/python/3.14.11/python-3.14.11-embed-amd64.zip",
    "sha256": "52b9775fe08eb7344068fb2ea161482cd78fdccbbe921603271cd60aaaec5964",
}
TAGS = {"cadquery-ocp-novtk": "cp314-cp314-win_amd64", "cadquery-ocp-proxy": "py3-none-any"}
PTH = b"python314.zip\r\n.\r\nvendor\r\n"


def digest(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def sources():
    """Read the exact wheel URLs and digests from the project lock."""
    lock = tomllib.loads((ROOT / "uv.lock").read_text("utf-8"))
    packages = {item["name"]: item for item in lock["package"]}
    project = tomllib.loads((ROOT / "pyproject.toml").read_text("utf-8"))["project"]
    if project["dependencies"] != [
        f"cadquery-ocp-novtk=={packages['cadquery-ocp-novtk']['version']}"
    ]:
        raise ValueError("The portable runtime must match the project's locked dependencies")
    result = [PYTHON]
    for name, tag in TAGS.items():
        package = packages[name]
        filename = f"{name.replace('-', '_')}-{package['version']}-{tag}.whl"
        (wheel,) = [w for w in package["wheels"] if w["url"].endswith("/" + filename)]
        if not re.fullmatch("sha256:[0-9a-f]{64}", wheel["hash"]):
            raise ValueError(f"Expected a locked SHA-256 for {filename}")
        result.append({"url": wheel["url"], "sha256": wheel["hash"][7:]})
    return result


def check_member(info):
    # Match Windows semantics even if a developer stages a ZIP on another OS.
    parts = info.orig_filename.removesuffix("/").split("/")
    for part in parts:
        if (
            not part
            or part.endswith((" ", "."))
            or re.search(r'[\\:<>|"?*\x00-\x1f]', part)
            or re.fullmatch(
                r"CON|PRN|AUX|NUL|CONIN\$|CONOUT\$|(?:COM|LPT)[0-9¹²³]",
                part.split(".")[0].rstrip(),
                re.I,
            )
        ):
            raise ValueError(f"Unsafe archive member {info.orig_filename!r}")
    if stat.S_IFMT(info.external_attr >> 16) not in (0, stat.S_IFREG, stat.S_IFDIR):
        raise ValueError(f"Unsupported archive entry {info.filename!r}")
    return parts[0]


def unpack(path, destination, *, expected=None, module=None):
    """Only regular archive files, in a new private staging tree. No wheel relocation."""
    data = path.read_bytes()
    sha256 = hashlib.sha256(data).hexdigest()
    if expected is not None and sha256 != expected:
        raise ValueError(f"SHA-256 mismatch for {path.name}")
    source = {"filename": path.name, "sha256": sha256}
    with zipfile.ZipFile(io.BytesIO(data)) as archive:
        seen = set()
        if module:
            if not re.fullmatch(rf"{module}-[^-/\\]+-py3-none-any\.whl", path.name):
                raise ValueError(f"Expected {module} pure wheel")
            meta = path.name.removesuffix("-py3-none-any.whl") + ".dist-info"
            headers = BytesHeaderParser().parsebytes(archive.read(f"{meta}/METADATA"))
            if (
                headers["Name"] != module.replace("_", "-")
                or meta != f"{module}-{headers['Version']}.dist-info"
                or f"{module}/__main__.py" not in archive.namelist()
            ):
                raise ValueError(f"Inconsistent CLI wheel {path.name}")
            wheel = BytesHeaderParser().parsebytes(archive.read(f"{meta}/WHEEL"))
            if wheel["Tag"] != "py3-none-any" or wheel["Root-Is-Purelib"] != "true":
                raise ValueError(f"Expected a pure Python wheel for {module}")
            source.update(version=headers["Version"], generator=wheel["Generator"])
        for info in archive.infolist():
            top = check_member(info)
            name = info.filename
            if (
                name.casefold() in seen
                or top.endswith(".data")
                or (module and top not in {module, meta})
            ):
                raise ValueError(f"Unexpected archive member {name!r}")
            seen.add(name.casefold())
            if info.is_dir():
                continue
            target = destination / name
            target.parent.mkdir(parents=True, exist_ok=True)
            with archive.open(info) as src, target.open("xb") as dst:
                shutil.copyfileobj(src, dst)
    return source


def launcher(module):
    return (
        "@echo off\r\n"
        "setlocal EnableExtensions DisableDelayedExpansion\r\n"
        'set "ERRORLEVEL="\r\n'
        f'"%~dp0runtime\\python.exe" -I -B -X utf8 -m {module} %*\r\n'
        "exit /b %ERRORLEVEL%\r\n"
    ).encode("ascii")


def pack(root, archive, metadata):
    files = sorted((path for path in root.rglob("*") if path.is_file()), key=Path.as_posix)
    metadata = {**metadata, "files": {p.relative_to(root).as_posix(): digest(p) for p in files}}
    manifest = root / "manifest.json"
    manifest.write_bytes((json.dumps(metadata, indent=2, sort_keys=True) + "\n").encode())
    # ZipInfo defaults to the ZIP epoch. Leave host paths, mtimes and permissions out.
    with zipfile.ZipFile(archive, "x") as output:
        for path in [*files, manifest]:
            info = zipfile.ZipInfo(path.relative_to(root).as_posix())
            info.create_system = 3
            info.external_attr = 0o100644 << 16
            info.compress_type = zipfile.ZIP_DEFLATED
            with path.open("rb") as src, output.open(info, "w") as dst:
                shutil.copyfileobj(src, dst)
    return digest(archive)


def stage(root, inputs, wheel, kit, examples):
    runtime = root / "runtime"
    vendor = runtime / "vendor"
    original = []
    for item in sources():
        path = inputs / item["url"].split("/")[-1]
        target = runtime if item == PYTHON else vendor
        record = unpack(path, target, expected=item["sha256"])
        original.append({**item, **record})
    notices = vendor / "cadquery_ocp_novtk"
    for name in (
        "LICENSE",
        "NOTICE",
        "THIRD-PARTY-NOTICES.txt",
        "CORRESPONDING-SOURCE.txt",
        "BUILD-MANIFEST.txt",
        "licenses/OpenCASCADE-OCCT/LICENSE_LGPL_21.txt",
        "licenses/OpenCASCADE-OCCT/OCCT_LGPL_EXCEPTION.txt",
    ):
        if not (notices / name).is_file():
            raise ValueError(f"Missing native notice {name}")
    (runtime / "python314._pth").write_bytes(PTH)
    for module, path in (("os_mech", wheel), ("os_mech_kit", kit)):
        if path:
            original.append(unpack(path, vendor, module=module))
            (root / (module.replace("_", "-") + ".cmd")).write_bytes(launcher(module))
    for name in examples:
        path = ROOT / name
        if not path.resolve().is_relative_to(ROOT / "examples") or path.is_symlink():
            raise ValueError(f"Expected a local example {name!r}")
        target = root / name
        target.parent.mkdir(exist_ok=True, parents=True)
        shutil.copyfile(path, target)
    shutil.copyfile(ROOT / "LICENSE", root / "LICENSE")
    shutil.copyfile(ROOT / "docs" / "portable.md", root / "README.md")
    shutil.copyfile(Path(__file__).with_name("verify.py"), root / "verify.py")
    return original


def smoke(archive, sha256, temp):
    relocated = temp / "便携 OS Mech"
    unpack(archive, relocated, expected=sha256)
    python = relocated / "runtime" / "python.exe"
    env = {**os.environ, "TEMP": str(temp), "TMP": str(temp)}
    result = subprocess.check_output(
        [python, "-I", "-B", "-X", "utf8", relocated / "verify.py"], cwd=temp, env=env, timeout=360
    )
    return json.loads(result)


def build(args):
    def git(*command):
        return subprocess.check_output([args.git, *command], cwd=ROOT).strip().decode()

    metadata = {
        "schema": "os-mech/portable/1",
        "target": "win_amd64",
        "commit": git("rev-parse", "HEAD"),
        "dirty": bool(git("status", "--porcelain")),
        "uv": subprocess.check_output([args.uv, "--version"], text=True).strip(),
        "python": sys.version.split()[0],
        "lock_sha256": digest(ROOT / "uv.lock"),
        "builder_sha256": digest(Path(__file__)),
    }
    examples = git("ls-files", "-z", "--", "examples/*.json").rstrip("\0").split("\0")
    out = args.out_dir.resolve()
    out.mkdir(exist_ok=False, parents=True)
    subprocess.run(
        [args.uv, "build", "--offline", "--wheel", "--python", sys.executable, "--out-dir", out],
        check=True,
        cwd=ROOT,
    )
    (wheel,) = out.glob("os_mech-*-py3-none-any.whl")
    archive = out / (wheel.name.removesuffix("-py3-none-any.whl") + "-win_amd64.zip")
    with tempfile.TemporaryDirectory(dir=out) as folder:
        temp = Path(folder)
        root = temp / "bundle"
        metadata["inputs"] = stage(root, args.inputs, wheel, args.kit_wheel, examples)
        checksum = pack(root, archive, metadata)
        result = {"archive": str(archive), "sha256": checksum, **metadata}
        if args.smoke:
            result["smoke"] = smoke(archive, checksum, temp)
    archive.with_suffix(".zip.sha256").write_bytes(f"{checksum}  {archive.name}\n".encode())
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--list-inputs", action="store_true", help="Show pins, without downloading")
    parser.add_argument("--inputs", type=Path, help="Directory of verified ZIP and wheels")
    parser.add_argument(
        "--out-dir", type=Path, help="New directory for the wheel, ZIP and checksum"
    )
    parser.add_argument("--uv", type=Path, help="Absolute path to uv")
    parser.add_argument("--git", type=Path, help="Absolute path to git")
    parser.add_argument("--kit-wheel", type=Path, help="Optional trusted local os_mech_kit wheel")
    parser.add_argument("--smoke", action="store_true", help="Run relocated Windows checks")
    args = parser.parse_args()
    if args.list_inputs:
        print(json.dumps(sources(), indent=2))
        return
    if not all((args.inputs, args.out_dir, args.uv, args.git)):
        parser.error("Supply --inputs, --out-dir, --uv and --git")
    if not args.uv.is_absolute() or not args.git.is_absolute():
        parser.error("Use absolute executable paths")
    if args.smoke and sys.platform != "win32":
        parser.error("--smoke requires Windows x64")
    try:
        print(json.dumps(build(args), indent=2))
    except (OSError, ValueError, KeyError, zipfile.BadZipFile, subprocess.SubprocessError) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    main()
