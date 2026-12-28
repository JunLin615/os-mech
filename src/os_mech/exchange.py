"""In-memory interchange and local edits of parts without construction history."""

from __future__ import annotations

import base64
import hashlib
import json
import math
import re
import subprocess
import sys
from copy import deepcopy

from . import model
from .engine import Part, build
from .errors import KernelError

_SCALES = {"mm": 1.0, "cm": 10.0, "m": 1000.0, "um": 0.001, "in": 25.4, "ft": 304.8}
_HEADER = re.compile(
    rb"CASCADE Topology V[123], \(c\) (?:Open Cascade|Matra-Datavision)\s+Locations \d+\s"
)
_ROOT = re.compile(rb"\*\s+[+\-]1 \d+\s*\Z")
# Flat source IDs remain literal. Reserve distinct namespaces for nested
# leaves and labels that must never be rebound across independent imports.
_UNRESOLVED = "~2unresolved/"
_NESTED = "~2path/"
_PATH_MARK = "os-mech/flattened-path/1"


def _unstable_instance(name: str) -> bool:
    return name.startswith(_UNRESOLVED)


class ExchangeError(KernelError):
    """An import failed. The available topology evidence accompanies the error."""

    def __init__(self, code: str, message: str, diagnostics: list):
        super().__init__(code, message)
        self.diagnostics = diagnostics


def _brep_envelope(data: bytes, path: str) -> None:
    # OCCT's stream overload returns void, even for some truncated files.
    payload = data.lstrip().removeprefix(b"DBRep_DrawableShape").lstrip()
    if (
        not data.isascii()
        or b"\0" in data
        or not _HEADER.match(payload)
        or not _ROOT.search(payload)
        or payload.count(b"CASCADE Topology") != 1
        or payload.count(b"TShapes ") != 1
    ):
        raise model.ModelError("invalid_brep", path, "Expected a complete ASCII OCCT BREP")


def resolve_brep(obj: dict, path: str, params: dict) -> dict:
    """Check the embedded payload without importing the native kernel."""
    location = model._child(path, "data")
    raw = model._required(obj, "data", path)
    try:
        if type(raw) is not str:
            raise ValueError
        data = base64.b64decode(raw, validate=True)
        if base64.b64encode(data).decode("ascii") != raw:
            raise ValueError
    except ValueError as exc:
        raise model.ModelError("invalid_base64", location, "Expected canonical base64") from exc
    digest = model._required(obj, "sha256", path)
    if type(digest) is not str or digest != hashlib.sha256(data).hexdigest():
        raise model.ModelError(
            "checksum_mismatch", model._child(path, "sha256"), "BREP digest disagrees with data"
        )
    _brep_envelope(data, location)
    return {"data": raw, "sha256": digest}


def _parse(data: bytes, options: dict, timeout_s: float) -> dict:
    # Limit native parser failures to one process. This is not an OS sandbox.
    payload = json.dumps(options, ensure_ascii=True).encode("ascii") + b"\n" + data
    try:
        child = subprocess.run(
            [sys.executable, "-m", "os_mech._exchange_reader"],
            input=payload,
            stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL,
            timeout=timeout_s,
            creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0),
            check=False,
        )
    except subprocess.TimeoutExpired as exc:
        raise ExchangeError("import_timeout", "CAD import exceeded its deadline", []) from exc
    except OSError as exc:
        raise ExchangeError("import_worker", "Could not start the CAD reader", []) from exc
    if child.returncode:
        raise ExchangeError("import_worker", "CAD reader terminated before completion", [])
    try:
        reply = model.loads(child.stdout.decode("ascii"))
    except (UnicodeError, model.ModelError) as exc:
        raise ExchangeError("import_worker", "Malformed CAD reader response", []) from exc
    if "error" in reply:
        error = reply["error"]
        if "path" in error:
            raise model.ModelError(error["code"], error["path"], error["message"])
        raise ExchangeError(error["code"], error["message"], reply["diagnostics"])
    return reply


def import_cad(
    data: bytes,
    *,
    format: str,
    units: str | None = None,
    repair: bool = False,
    timeout_s: float = 60.0,
) -> dict:
    """Read STEP or ASCII BREP bytes into a portable mm design or static assembly.

    BREP needs an explicit unit. For STEP, an optional unit asserts the source
    declaration. A request to repair applies only to failing shapes.
    """
    if type(data) is not bytes or not data:
        raise model.ModelError("invalid_data", "data", "Expected nonempty bytes")
    if type(format) is not str or format not in ("step", "brep"):
        raise model.ModelError("unsupported_format", "format", "Expected 'step' or 'brep'")
    if units is not None and (type(units) is not str or units not in _SCALES):
        raise model.ModelError("unsupported_units", "units", f"Expected one of {list(_SCALES)}")
    if type(repair) is not bool:
        raise model.ModelError("invalid_type", "repair", "Expected a boolean")
    timeout = model._number(timeout_s, "timeout_s", {}, positive=True)
    if timeout > 86400:
        raise model.ModelError("invalid_number", "timeout_s", "Expected at most 86400 seconds")
    if format == "brep":
        if units is None:
            raise model.ModelError("missing_units", "units", "BREP has no length unit")
        _brep_envelope(data, "data")
    elif (
        not data.lstrip().startswith(b"ISO-10303-21;")
        or not data.rstrip().endswith(b"END-ISO-10303-21;")
        or b"\0" in data
    ):
        raise model.ModelError("invalid_step", "data", "Expected a complete ISO 10303-21 file")
    return _parse(data, {"format": format, "units": units, "repair": repair}, timeout)


def _part(subject: Part | dict) -> Part:
    if isinstance(subject, Part):
        return subject
    return build(subject)


def recognize(subject: Part | dict) -> dict:
    """Recognize analytic features and produce reusable local frames on a single solid."""
    from . import _exchange_features

    return _exchange_features.recognize(_part(subject))


def _available(prefix: str, names) -> str:
    key, suffix = prefix, 1
    while key in names:
        suffix += 1
        key = f"{prefix}-{suffix}"
    return key


def edit_bore(design: dict, reference: dict, *, diameter_mm: float) -> dict:
    """Resize one recognized straight cylindrical stage. A zero diameter fills it."""
    from .references import resolve_reference

    target = model._literal(diameter_mm, "diameter_mm")
    if target < 0:
        raise model.ModelError("invalid_number", "diameter_mm", "Expected a nonnegative diameter")
    before = build(design)
    binding = resolve_reference(before, reference)
    if reference["kind"] != "hole":
        raise model.ModelError("invalid_reference", "reference.kind", "Expected a hole reference")
    if binding["status"] != "matched":
        raise model.ModelError("unresolved_reference", "reference", f"Hole is {binding['status']}")
    old = binding["match"]["signature"]
    radius, length = old["radius_mm"], old["length_mm"]
    if target == 2 * radius:
        return deepcopy(design)

    candidate = deepcopy(design)
    nodes = candidate["features"] = list(candidate["features"])
    names = {f["id"] for f in nodes}

    def tool(operation: str, dimension: float | str) -> None:
        key = _available(f"bore-{operation}-tool", names)
        name = _available(f"bore-{operation}", names)
        names.update((key, name))
        nodes.append(
            {
                "id": key,
                "op": "cylinder",
                "origin": [0, 0, 0],
                "frame": deepcopy(old["frame"]),
                "radius": dimension,
                "height": length,
            }
        )
        nodes.append({"id": name, "op": operation, "left": candidate["result"], "right": key})
        candidate["result"] = name

    if target < 2 * radius:
        tool("fuse", radius)
    if target:
        params = candidate.setdefault("parameters", {})
        parameter = _available("bore-radius", params)
        params[parameter] = target / 2
        tool("cut", "$" + parameter)

    after = build(candidate)
    # A cut that breaks through a side wall can still produce a valid solid.
    delta = math.pi * (radius - target / 2) * (radius + target / 2) * length
    actual = after.volume_mm3 - before.volume_mm3
    if (
        not math.isfinite(delta)
        or delta * actual <= 0
        or not math.isclose(actual, delta, rel_tol=1e-7, abs_tol=1e-9)
    ):
        raise KernelError("bore_intersection", "The edit did not change a complete annular volume")
    changed = resolve_reference(after, binding["match"])
    result = changed["match"]
    if target == 0:
        valid = changed["status"] == "deleted"
    else:
        valid = (
            result is not None
            and math.isclose(result["signature"]["radius_mm"], target / 2, abs_tol=1e-7)
            and all(
                math.dist(result["signature"][key], old[key]) <= 1e-6
                for key in ("start_mm", "end_mm")
            )
        )
    if not valid:
        raise KernelError("bore_unverified", "Could not verify an isolated bore edit")
    return candidate


def compare_cad(before, after) -> dict:
    """Compare two import results, designs, parts or assemblies in their supplied frames."""
    from . import _exchange_compare

    return _exchange_compare.compare(before, after)
