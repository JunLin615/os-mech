"""Resolve line and circular-arc chains without loading the CAD backend."""

import math

from . import model


def _arc(start: list, through: list, end: list, path: str) -> None:
    # Test the sine of the angle between chords independently of their lengths.
    chords = []
    for point in (through, end):
        delta = [b - a for a, b in zip(start, point, strict=True)]
        length = math.hypot(*delta)
        if not math.isfinite(length) or not length:
            raise model.ModelError("invalid_arc", path, "Expected distinct finite arc points")
        chords.append([d / length for d in delta])
    a, b = chords
    minors = [a[i] * b[j] - a[j] * b[i] for i in range(len(a)) for j in range(i)]
    if math.hypot(*minors) <= 1e-12:
        raise model.ModelError("invalid_arc", path, "Arc points must be noncollinear")


def _chain(value: object, path: str, params: dict, *, spine: bool, revolve: bool = False) -> dict:
    obj = model._object(value, path)
    model._fields(obj, path, ("start", "segments"))

    def point(raw: object, location: str) -> list:
        result = model._vector(raw, location, params, 3 if spine else 2)
        if revolve and result[0] < 0:
            raise model.ModelError("invalid_number", f"{location}[0]", "Radius must be nonnegative")
        return result

    start = current = point(obj["start"], f"{path}.start")
    source = model._array(obj["segments"], f"{path}.segments")
    segments = []
    seen = {tuple(start)}
    code = "invalid_path" if spine else "invalid_profile"
    for i, raw in enumerate(source):
        location = f"{path}.segments[{i}]"
        segment = model._object(raw, location)
        if "line" in segment:
            model._fields(segment, location, ("line",))
            end = point(segment["line"], f"{location}.line")
            segments.append({"line": end})
        elif "arc" in segment:
            model._fields(segment, location, ("arc",))
            arc = model._object(segment["arc"], f"{location}.arc")
            model._fields(arc, f"{location}.arc", ("through", "to"))
            through = point(arc["through"], f"{location}.arc.through")
            end = point(arc["to"], f"{location}.arc.to")
            _arc(current, through, end, f"{location}.arc")
            segments.append({"arc": {"through": through, "to": end}})
        else:
            raise model.ModelError("invalid_segment", location, "Expected a line or an arc")
        closing = not spine and end == start and i == len(source) - 1
        if end == current or (tuple(end) in seen and not closing):
            raise model.ModelError(code, location, "Collapsed segment or repeated vertex")
        seen.add(tuple(end))
        current = end

    if not spine and all("line" in entry for entry in segments):
        polygon = [start, *(entry["line"] for entry in segments)]
        model._profile(polygon[:-1] if current == start else polygon, path, {}, revolve)
    return {"start": start, "segments": segments}


def resolve_profile(value: object, path: str, params: dict, revolve: bool = False) -> dict | list:
    """Accept the original implicit polygon or one closed line/arc boundary."""
    if type(value) is dict:
        return _chain(value, path, params, spine=False, revolve=revolve)
    return model._profile(value, path, params, revolve)


def resolve_feature(obj: dict, path: str, params: dict) -> dict:
    """Return just the operation-specific fields of a loft or sweep."""
    obj = model._object(obj, path)
    op = model._required(obj, "op", path)
    if op == "sweep":
        model._fields(obj, path, ("op", "profile", "path"), ("id", "frame"))
        return {
            "profile": resolve_profile(obj["profile"], f"{path}.profile", params),
            "path": _chain(obj["path"], f"{path}.path", params, spine=True),
        }
    if op != "loft":
        raise model.ModelError("unsupported_op", f"{path}.op", "Expected loft or sweep")

    model._fields(obj, path, ("op", "sections", "ruled"), ("id", "frame"))
    if type(obj["ruled"]) is not bool:
        raise model.ModelError("invalid_type", f"{path}.ruled", "Expected a Boolean")
    raw_sections = model._array(obj["sections"], f"{path}.sections")
    if len(raw_sections) < 2:
        raise model.ModelError("invalid_loft", f"{path}.sections", "Expected two or more sections")
    sections = []
    for i, raw in enumerate(raw_sections):
        location = f"{path}.sections[{i}]"
        section = model._object(raw, location)
        model._fields(section, location, ("z", "profile"))
        z = model._number(section["z"], f"{location}.z", params)
        if sections and z <= sections[-1]["z"]:
            raise model.ModelError(
                "invalid_loft", f"{location}.z", "Section heights must be strictly increasing"
            )
        profile = resolve_profile(section["profile"], f"{location}.profile", params)
        sections.append({"z": z, "profile": profile})
    return {"sections": sections, "ruled": obj["ruled"]}
