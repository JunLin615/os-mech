"""Check a stepped barrel against a conservative envelope of external straight segments."""

import argparse
import hashlib
import json
import math
import sys
from pathlib import Path

from os_mech import Frame, KernelError, ModelError, build, loads

STATIONS_MM = (0.0, 8.0)
MINIMUM_MM = 0.5


def _identity(value):
    data = json.dumps(value, sort_keys=True, separators=(",", ":"), allow_nan=False)
    return "sha256:" + hashlib.sha256(data.encode("ascii")).hexdigest()


def _fields(obj, keys, path):
    if type(obj) is not dict or any(type(k) is not str for k in obj):
        raise ModelError("invalid_type", path, "Expected an object with string keys")
    for key in keys:
        if key not in obj:
            raise ModelError("missing_field", f"{path}.{key}", f"Missing field {key!r}")
    for key in obj:
        if key not in keys:
            raise ModelError("unknown_field", f"{path}.{key}", f"Unexpected field {key!r}")


def _name(value, path):
    if type(value) is not str or not value.strip() or not value.isprintable():
        raise ModelError("invalid_id", path, "Expected a nonblank printable identifier")
    return value


def _number(value, path):
    if type(value) in (int, float):
        try:
            if math.isfinite(value):
                return float(value)
        except OverflowError:
            pass
    raise ModelError("invalid_number", path, "Expected a finite number")


def _array(value, path, length=None):
    if type(value) is not list or not value or (length is not None and len(value) != length):
        message = "Expected a nonempty array" if length is None else f"Expected {length} entries"
        raise ModelError("invalid_type", path, message)
    return value


def _coordinates(value, path, length):
    return [_number(n, f"{path}[{i}]") for i, n in enumerate(_array(value, path, length))]


def _samples(document):
    _fields(document, ("schema", "units", "source", "scope", "frame", "segments"), "$")
    if document["schema"] != "example/straight-segments/1":
        raise ModelError("unsupported_schema", "$.schema", "Expected example/straight-segments/1")
    if document["units"] != "mm":
        raise ModelError("unsupported_units", "$.units", "Expected millimetres")
    source, scope = document["source"], document["scope"]
    _fields(source, ("id", "revision"), "$.source")
    provenance = {key: _name(source[key], f"$.source.{key}") for key in ("id", "revision")}
    _fields(scope, ("kind", "stations_mm", "sample_ids"), "$.scope")
    if scope["kind"] != "listed_straight_segments":
        raise ModelError("unsupported_scope", "$.scope.kind", "Expected listed straight segments")
    stations = _coordinates(scope["stations_mm"], "$.scope.stations_mm", 2)
    if tuple(stations) != STATIONS_MM:
        raise ModelError("invalid_stations", "$.scope.stations_mm", "Expected local Z = 0 to 8 mm")
    manifest = _array(scope["sample_ids"], "$.scope.sample_ids")
    names = [_name(name, f"$.scope.sample_ids[{i}]") for i, name in enumerate(manifest)]
    if len(set(names)) != len(names):
        raise ModelError("duplicate_id", "$.scope.sample_ids", "Repeated sample identifier")

    segments = {}
    for i, raw in enumerate(_array(document["segments"], "$.segments")):
        path = f"$.segments[{i}]"
        _fields(raw, ("id", "start", "end"), path)
        name = _name(raw["id"], f"{path}.id")
        if name in segments:
            raise ModelError("duplicate_id", f"{path}.id", f"Repeated segment {name!r}")
        row = {"id": name}
        for key, z in zip(("start", "end"), stations, strict=True):
            point = _coordinates(raw[key], f"{path}.{key}", 3)
            if point[2] != z:
                raise ModelError("invalid_station", f"{path}.{key}[2]", f"Expected Z = {z} mm")
            row[key] = point
        segments[name] = row
    if set(names) != segments.keys():
        raise ModelError("sample_mismatch", "$.segments", "Samples differ from the declared set")
    return {
        "units": "mm",
        "source": provenance,
        "scope": {"kind": scope["kind"], "stations_mm": stations, "sample_ids": sorted(names)},
        "segments": [segments[name] for name in sorted(names)],
    }


def _envelope(segments):
    stations = []
    for key, z in zip(("start", "end"), STATIONS_MM, strict=True):
        radii = {s["id"]: math.hypot(*s[key][:2]) for s in segments}
        radius = _number(max(radii.values()), "$.segments")
        owners = [name for name, r in radii.items() if r == radius]
        stations.append({"z_mm": z, "radius_mm": radius, "sample_ids": owners})
    # The norm of each linearly interpolated transverse vector is bounded
    # by the linear interpolation of the two endpoint maxima.
    profile = [[0, STATIONS_MM[0]]]
    profile.extend([s["radius_mm"], s["z_mm"]] for s in stations if s["radius_mm"] > 0)
    profile.append([0, STATIONS_MM[1]])
    if len(profile) < 3:
        raise ModelError("empty_envelope", "$.segments", "All samples lie on the axis")
    return stations, profile


def _solid(profile, frame, **parameters):
    return {
        "schema": "os-mech/design/1",
        "units": "mm",
        "parameters": parameters,
        "features": [
            {"id": "solid", "op": "revolve", "profile": profile, "frame": frame.to_dict()}
        ],
        "result": "solid",
    }


def evaluate(document: dict, *, bore: float = 9.0, step: Path | None = None) -> dict:
    """Return mechanical evidence for the listed lines and the fixed 0.5 mm criterion."""
    bore = _number(bore, "bore")
    if not 0 < bore < 13:
        raise ModelError("invalid_bore", "bore", "Expected 0 < bore radius < 13 mm")
    samples = _samples(document)
    frame = Frame.from_dict(document["frame"])
    stations, profile = _envelope(samples["segments"])
    envelope_design = _solid(profile, frame)
    envelope = build(envelope_design)
    barrel_profile = [["$bore", -1], [15, -1], [15, 9], [13, 9], [13, 4], ["$bore", 4]]
    barrel = build(_solid(barrel_profile, frame, bore=bore))
    check = {
        "id": "envelope",
        "kind": "clearance",
        "against": envelope_design,
        "minimum_mm": MINIMUM_MM,
    }
    report = barrel.report({"schema": "os-mech/requirements/1", "units": "mm", "checks": [check]})
    nearest = report["checks"][0].get("nearest_mm")
    inverse = frame.inverse()
    result = {
        "schema": "example/beam-clearance/1",
        "status": report["status"],
        **samples,
        "sample_set_id": _identity(samples),
        "frame": frame.to_dict(),
        "pose_id": _identity({"units": "mm", "frame": frame.to_dict()}),
        "envelope": {
            "design_id": envelope.design_id,
            "stations": stations,
            "profile_rz_mm": profile,
            "volume_mm3": envelope.volume_mm3,
        },
        "report": report,
        "nearest_local_mm": [list(inverse.point(p)) for p in nearest] if nearest else None,
        "scope_note": "Mechanical clearance to the sample envelope only. Optical occlusion is unevaluated.",
    }
    if step is not None:
        data = barrel.step_bytes()
        with step.open("xb") as stream:
            stream.write(data)
        result["step"] = {
            "path": str(step),
            "design_id": barrel.design_id,
            "pose_id": result["pose_id"],
            "sha256": hashlib.sha256(data).hexdigest(),
        }
    return {**result, "evidence_id": _identity(result)}


class _Parser(argparse.ArgumentParser):
    def error(self, message):
        raise ModelError("usage", "arguments", message)


def main(argv=None):
    parser = _Parser(description=__doc__, allow_abbrev=False)
    parser.add_argument("input", help="Straight-segment JSON file or - for stdin")
    parser.add_argument("--bore", action="append", help="Small bore radius in mm (default 9)")
    parser.add_argument("--step", action="append", type=Path, help="New barrel STEP file")
    try:
        args = parser.parse_args(argv)
        if len(args.bore or []) > 1 or len(args.step or []) > 1:
            parser.error("Supply each option at most once")
        bore = loads(args.bore[0]) if args.bore else 9.0
        data = sys.stdin.buffer.read() if args.input == "-" else Path(args.input).read_bytes()
        result = evaluate(
            loads(data.decode("utf-8-sig")), bore=bore, step=args.step[0] if args.step else None
        )
    except ModelError as exc:
        error = {"code": exc.code, "path": exc.path, "message": str(exc)}
        result = {"status": "error", "error": error}
    except KernelError as exc:
        error = {"code": exc.code, "feature": exc.feature, "message": str(exc)}
        result = {"status": "unknown", "error": error}
    except (OSError, UnicodeError, ImportError) as exc:
        backend = isinstance(exc, ImportError)
        error = {"code": "backend_import" if backend else "input_output", "message": str(exc)}
        result = {"status": "unknown" if backend else "error", "error": error}
    print(json.dumps(result, allow_nan=False, separators=(",", ":")))
    return {"pass": 0, "fail": 1, "error": 2, "unknown": 3}[result["status"]]


if __name__ == "__main__":
    raise SystemExit(main())
