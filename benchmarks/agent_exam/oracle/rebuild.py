"""Rebuild submitted data using the SDK and compare neutral exports in world space.

No candidate modules are imported. The SDK is needed here to establish what
the submitted history builds, never to generate acceptance geometry.
"""

from collections import Counter
from hashlib import sha256

from os_mech import Assembly, Frame, build, loads

from .geometry import (
    VOL,
    Invalid,
    Uncertain,
    Y,
    bounds,
    by_extents,
    elbow,
    fuse,
    horizontal,
    read_step,
    rotate,
    translate,
    vertical,
    volume,
)
from .optics import C


def read(path):
    if path.is_symlink() or not path.is_file():
        raise Uncertain(f"Missing or linked input {path.name}")
    return path.read_bytes()


def document(data):
    value = loads(data.decode("utf-8"))
    if not isinstance(value, dict) or not value:
        raise Invalid("Expected a nonempty JSON object")
    return value


def digest(data):
    return sha256(data).hexdigest()


def order(bodies):
    # All required layouts have distinct lower Z except the two jaws.
    return sorted(bodies, key=lambda s: (round(bounds(s)[2], 5), bounds(s)[0]))


def _match(r, label, actual, reference):
    for i, (a, b) in enumerate(zip(by_extents(actual, reference), reference, strict=True)):
        r.same(f"{label}_{i}", a, b)


def _ancestry(r, design, donor):
    nodes = {f["id"]: f for f in design["features"]}
    node = nodes[design["result"]]
    history = []
    while node["op"] in ("cut", "combine"):
        if node.get("mode", "cut") != "cut":
            break
        history.append(node["id"])
        node = nodes[node["left"] if node["op"] == "cut" else node["source"]]
    if not r.record(
        "import_first",
        bool(history) and node["op"] == "brep",
        source_operation=node["op"],
        cut_chain=history[::-1],
    ):
        return
    source = build(
        {"schema": "os-mech/design/1", "units": "mm", "features": [node], "result": node["id"]}
    )
    (imported,) = read_step(source.step_bytes(), 1)
    r.same("embedded_donor", imported, donor)


def _tilt(r, assembly, parts, positions):
    moving = [n for n in assembly.instances.values() if "joint" in n]
    if not r.record("revolute", len(moving) == 1 and moving[0]["joint"]["type"] == "revolute"):
        return
    node = moving[0]
    joint = node["joint"]
    parent = assembly.frames(positions).get(node.get("parent"), Frame())
    direction = parent.direction(joint["axis"])
    pivot = parent.point(joint["pivot"])
    # An arbitrary point on the specified pivot line defines the same motion.
    sign = 1 if direction[1] > 0 else -1
    r.vector("joint_direction", direction, (0, sign, 0))
    r.vector("joint_pivot_xz_mm", (pivot[0], pivot[2]), (C[0], C[2]))
    base = assembly.positions(positions)[node["id"]]
    for angle in (0, -15):
        value = base + sign * (angle - 15)
        lo, hi = joint["limits"]
        if not r.record(f"joint_limit_{angle}", lo <= value <= hi, value=value, limits=[lo, hi]):
            continue
        current = read_step(assembly.step_bytes(positions={node["id"]: value}), 2)
        _match(r, f"joint_pose_{angle}", current, [parts[0], rotate(parts[1], C, Y, angle - 15)])


def _repeated_jaw(r, assembly, parts, positions):
    counts = Counter(n["part"] for n in assembly.instances.values())
    twice = [name for name, n in counts.items() if n == 2]
    if not r.record("one_repeated_design", len(twice) == 1, quantities=dict(counts)):
        return
    (jaw,) = read_step(assembly.parts[twice[0]].step_bytes(), 1)
    for i in (1, 2):
        r.near(f"reused_jaw_{i}_mm3", volume(parts[i]), volume(jaw), VOL)
    # An externally posed assembly is also valid. If slide joints are declared,
    # exercise their actual signed commands, including transformed parent axes.
    nodes = [n for n in assembly.instances.values() if n["part"] == twice[0]]
    base = assembly.positions(positions)
    if not base:
        return
    if not r.record(
        "two_slides",
        len(base) == 2 and all(n.get("joint", {}).get("type") == "prismatic" for n in nodes),
    ):
        return
    frames = assembly.frames(positions)
    b = bounds(jaw)
    centre = [(a + c) / 2 for a, c in zip(b[:3], b[3:], strict=True)]
    for distance in (6, 12):
        commands = {}
        for node in nodes:
            key = node["id"]
            sign = 1 if frames[key].point(centre)[0] > 0 else -1
            axis = frames.get(node.get("parent"), Frame()).direction(node["joint"]["axis"])
            value = base[key] + distance * sign * (1 if axis[0] > 0 else -1)
            lo, hi = node["joint"]["limits"]
            if not r.record(
                f"travel_{distance}_{key}", lo <= value <= hi, value=value, limits=[lo, hi]
            ):
                return
            commands[key] = value
        opened = read_step(assembly.step_bytes(positions=commands), 4)
        _match(
            r,
            f"opening_{20 + 2 * distance}",
            opened,
            [parts[0], translate(parts[1], x=-distance), translate(parts[2], x=distance), parts[3]],
        )


def verify_model(r, case, folder, design, parts, stock):
    if len(parts) == 1:
        model = build(design)
        data = model.step_bytes()
        if case == "step-rework":
            _ancestry(r, design, stock["donor"])
    else:
        model = Assembly(design)
        pose_path = folder / "positions.json"
        positions = document(read(pose_path)) if pose_path.exists() else None
        data = model.step_bytes(positions=positions)
        if case == "tilt-cell":
            _tilt(r, model, parts, positions)
        if case == "parallel-grip":
            _repeated_jaw(r, model, parts, positions)
    _match(r, "rebuild", read_step(data, len(parts)), parts)


def side_files(r, case, folder, parts, stock):
    if case == "gasket-case":
        free = build(document(read(folder / "gasket_free.json")))
        (body,) = read_step(free.step_bytes(), 1)
        if (folder / "gasket_free.step").exists():
            (exported,) = read_step(read(folder / "gasket_free.step"), 1)
            r.same("free_rebuild", body, exported)
            body = exported
        stock["free"] = body
    if case == "fixture-bridge":
        # Without an optional assembly, the grade uses registered overlays
        # of the issued originals and the plate, all in world coordinates.
        expected = [stock["near"], stock["far"], parts[0]]
        if (folder / "assembly.step").exists():
            _match(r, "posed_step", read_step(read(folder / "assembly.step"), 3), expected)
        if (folder / "assembly.json").exists():
            scene = Assembly(document(read(folder / "assembly.json")))
            _match(r, "posed_design", read_step(scene.step_bytes(), 3), expected)
    if case == "duct-bracket":
        for name, expected in (
            ("air", vertical(24, 22, 14, -5, 32)),
            ("cable", fuse(vertical(64, 16, 4, -8, 4), elbow(), horizontal(64, 16, 4, 28, 58))),
        ):
            if (folder / f"{name}.step").exists():
                (gauge,) = read_step(read(folder / f"{name}.step"), 1)
                r.same(name + "_supplied_gauge", gauge, expected)
