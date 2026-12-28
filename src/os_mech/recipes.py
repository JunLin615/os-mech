"""Small, editable feature examples for discovery without loading the CAD kernel."""

from copy import deepcopy

from . import _advanced_fields, model


class _Recipe:
    """Keep each required field's example value beside its description."""

    def __init__(self, guide: str, summary: str, *operands: dict, **fields: tuple[object, str]):
        self.guide = guide
        self.summary = summary
        self.operands = operands
        self.fields = fields


_FRAME = (
    "Place the result by frame name or {origin, x, z} with XYZ origin and orthogonal unit axes."
)
_OPTIONS = {
    "frame": _FRAME,
    "hand": "right (default) or left. Both rise along +Z.",
    "trim": "UV polygon, {center, radius} circle or {outer, holes} in the knot domain.",
    "join": "round (default) or intersection for extended faces.",
    "state": "formed (default) or flat for the developed blank.",
    "holes": "One or more holes with zero-based leg, [along, across] center and positive radius.",
}

_STOCK = {"id": "stock", "op": "box", "origin": [0, 0, 0], "size": [12, 8, 6]}
_DRILL = {"id": "drill", "op": "cylinder", "origin": [3, 4, -1], "radius": 1, "height": 8}
_TOP = {"type": "plane", "normal": [0, 0, 1], "point": [6, 4, 6]}
_SOURCE = ("stock", "ID of a preceding solid to modify.")
_BASE = ([0, 0, 0], "Base center [x, y, z].")
_HEIGHT = (6, "Positive length along local +Z.")
_Z = (0, "Starting Z coordinate.")
_EDGES = (
    [[0, 0, 3]],
    "One XYZ point per selected edge, away from vertices. Include tangent chains.",
)
_MODE = ("cut", "cut, fuse or common. For common, intersect the stock with the union of tools.")
_TOOLS = "Nonempty list of distinct earlier tool IDs excluding the stock."
_PITCH = (3, "Positive rise along +Z per revolution.")
_TURNS = (1.5, "Number of revolutions in (0, 128]. Fractions are valid.")
_POLYGON = "Simple nonzero-area polygon of 3+ distinct XY points (auto-closed) or line/arc chain."
_SPLINE = "Use degree 1..25 below the pole count. Clamped knots and positive weights are optional."


def _placement(x):
    return {"origin": [x, 0, 0], "x": [1, 0, 0], "z": [0, 0, 1]}


_RECIPES = {
    "box": _Recipe(
        "protocol",
        "Build a rectangular solid along the local axes.",
        origin=(_STOCK["origin"], "Minimum corner [x, y, z]."),
        size=(_STOCK["size"], "Three positive side lengths [dx, dy, dz]."),
    ),
    "cylinder": _Recipe(
        "protocol",
        "Build a solid cylinder from its base along local +Z.",
        origin=_BASE,
        radius=(2, "Positive radius of the circular base."),
        height=_HEIGHT,
    ),
    "extrude": _Recipe(
        "profiles",
        "Extrude a simple XY boundary into a prism.",
        profile=([[0, 0], [6, 0], [0, 4]], _POLYGON),
        z=_Z,
        height=_HEIGHT,
    ),
    "revolve": _Recipe(
        "profiles",
        "Rotate a profile one full turn about local Z.",
        profile=(
            [[1, 0], [3, 0], [3, 5], [1, 5]],
            "Simple [radius, z] polygon or line/arc chain with nonnegative radii throughout.",
        ),
    ),
    **{
        op: _Recipe(
            "protocol",
            summary,
            _STOCK,
            _DRILL,
            left=("stock", "ID of an earlier solid used as the left operand."),
            right=("drill", "ID of an earlier solid used as the right operand."),
        )
        for op, summary in {
            "cut": "Subtract right from left, leaving one connected solid.",
            "fuse": "Join left and right into one connected solid.",
            "common": "Keep the positive-volume intersection of left and right.",
        }.items()
    },
    "transform": _Recipe(
        "frames",
        "Apply a rigid placement to a copy of a solid.",
        _STOCK,
        source=_SOURCE,
        frame=(_placement(10), _FRAME),
    ),
    "loft": _Recipe(
        "profiles",
        "Join parallel profiles into a solid.",
        sections=(
            [
                {"z": 0, "profile": [[0, 0], [6, 0], [0, 6]]},
                {"z": 5, "profile": [[0, 0], [3, 0], [0, 3]]},
            ],
            "At least two {z, profile} sections in increasing Z order. " + _POLYGON,
        ),
        ruled=(
            True,
            "Boolean. Use true for straight generators or false for smooth interpolation.",
        ),
    ),
    "sweep": _Recipe(
        "profiles",
        "Transport a profile along an open path.",
        profile=([[-1, -1], [1, -1], [1, 1], [-1, 1]], "Relative to the path start. " + _POLYGON),
        path=(
            {"start": [0, 0, 0], "segments": [{"arc": {"through": [2, 0, 4], "to": [5, 0, 5]}}]},
            "XYZ start and tangent line/arc segments. The initial tangent must be +Z.",
        ),
    ),
    "shell": _Recipe(
        "finishing",
        "Hollow a solid inward and remove selected planar faces.",
        _STOCK,
        source=_SOURCE,
        openings=([_TOP], "One or more plane selectors, each matching a unique source face."),
        thickness=(1, "Inward wall thickness above 1e-6 mm. Leave room for a cavity."),
    ),
    "fillet": _Recipe(
        "finishing",
        "Round selected edges with a constant radius.",
        _STOCK,
        source=_SOURCE,
        edges=_EDGES,
        radius=(1, "Positive rounding radius that fits the adjacent faces."),
    ),
    "chamfer": _Recipe(
        "finishing",
        "Bevel selected edges with equal setbacks.",
        _STOCK,
        source=_SOURCE,
        edges=_EDGES,
        distance=(1, "Positive setback along both adjacent faces."),
    ),
    "sphere": _Recipe(
        "solids",
        "Build a solid sphere.",
        center=([0, 0, 0], "Sphere center [x, y, z]."),
        radius=(3, "Positive sphere radius."),
    ),
    "cone": _Recipe(
        "solids",
        "Build a cone or frustum along local +Z.",
        origin=_BASE,
        radii=([4, 2], "Unequal nonnegative [bottom, top] radii. Either can be zero."),
        height=_HEIGHT,
    ),
    "mirror": _Recipe(
        "solids",
        "Reflect a solid across a plane.",
        _STOCK,
        source=_SOURCE,
        point=([0, 0, 0], "XYZ point on the mirror plane."),
        normal=([1, 0, 0], "Unit XYZ normal to the mirror plane."),
    ),
    "scale": _Recipe(
        "solids",
        "Scale a solid uniformly about a fixed point.",
        _STOCK,
        source=_SOURCE,
        center=([0, 0, 0], "XYZ point that stays fixed."),
        factor=(2, "Positive dimensionless multiplier for every length."),
    ),
    "combine": _Recipe(
        "solids",
        "Apply several tools to one stock in a single Boolean operation.",
        _STOCK,
        _DRILL,
        {**_DRILL, "id": "second", "origin": [9, 4, -1]},
        source=_SOURCE,
        mode=_MODE,
        tools=(["drill", "second"], _TOOLS),
    ),
    "pattern": _Recipe(
        "solids",
        "Apply multiple placed copies of one tool to a solid.",
        _STOCK,
        _DRILL,
        source=_SOURCE,
        mode=_MODE,
        tool=("drill", "ID of the earlier solid to repeat."),
        placements=(
            [_placement(0), _placement(6)],
            "One or more frame names or {origin, x, z} frames. Include the initial pose.",
        ),
    ),
    "fragment": _Recipe(
        "solids",
        "Keep one selected solid from a Boolean result.",
        _STOCK,
        {"id": "slot", "op": "box", "origin": [5, -1, -1], "size": [2, 10, 8]},
        source=_SOURCE,
        mode=_MODE,
        tools=(["slot"], _TOOLS),
        point=([2, 4, 3], "XYZ point strictly inside one fragment before output placement."),
    ),
    "spline_extrude": _Recipe(
        "advanced",
        "Extrude a spline boundary, closing any final gap with a straight line.",
        curves=(
            [{"degree": 2, "poles": [[0, 0], [3, 4], [6, 0]]}],
            "List of 2D B-splines with matching endpoints. " + _SPLINE,
        ),
        z=_Z,
        height=_HEIGHT,
    ),
    "spline_sweep": _Recipe(
        "advanced",
        "Sweep a circular disk along a spatial spline.",
        path=(
            {"degree": 2, "poles": [[0, 0, 0], [0, 0, 6], [6, 0, 6]]},
            "One open regular C1 B-spline with XYZ poles. " + _SPLINE,
        ),
        radius=(0.5, "Positive disk radius small enough to avoid folds and self-contact."),
    ),
    "surface_thicken": _Recipe(
        "advanced",
        "Offset a regular C1 spline surface and close its sides.",
        surface=(
            {
                "u_degree": 1,
                "v_degree": 1,
                "poles": [[[0, 0, 0], [0, 4, 0]], [[6, 0, 0], [6, 4, 0]]],
            },
            "Rectangular XYZ pole grid indexed [u][v] with a degree per direction.",
        ),
        thickness=(1, "Nonzero signed offset. Positive follows the U cross V normal."),
    ),
    "sew": _Recipe(
        "advanced",
        "Sew matching surface patches into one closed solid.",
        patches=(
            [
                {"polygon": [[0, 0, 0], [0, 4, 0], [4, 0, 0]]},
                {"polygon": [[0, 0, 0], [4, 0, 0], [0, 0, 4]]},
                {"polygon": [[0, 0, 0], [0, 0, 4], [0, 4, 0]]},
                {"polygon": [[4, 0, 0], [0, 4, 0], [0, 0, 4]]},
            ],
            "Planar XYZ polygons or spline surfaces with optional UV trims. Match all seams.",
        ),
    ),
    "guided_loft": _Recipe(
        "advanced",
        "Loft strictly convex sections along synchronized spline rails.",
        rails=(
            [
                {"degree": 2, "poles": [[x, y, 0], [2 * x, 2 * y, 3], [x, y, 6]]}
                for x, y in ((-1, -1), (1, -1), (0, 1))
            ],
            "At least three cyclic XYZ splines with the same degree, knots, weights "
            "and strictly increasing sequence of Z pole coordinates.",
        ),
    ),
    "helix": _Recipe(
        "advanced",
        "Coil a round wire about local Z starting at [radius, 0, 0].",
        radius=(4, "Positive distance from axis to wire centerline."),
        wire_radius=(
            0.5,
            "Positive wire radius below the coil radius. Leave clearance between turns.",
        ),
        pitch=_PITCH,
        turns=_TURNS,
    ),
    "thread": _Recipe(
        "advanced",
        "Sweep a helical ridge or cutter about local Z without stock.",
        profile=(
            [[4, -0.5], [5, 0], [4, 0.5]],
            "Absolute [radius, z] polygon or line/arc chain. "
            "Keep radius positive and Z span below pitch.",
        ),
        pitch=_PITCH,
        turns=_TURNS,
    ),
    "draft": _Recipe(
        "advanced",
        "Taper selected walls while preserving a neutral section.",
        _STOCK,
        source=_SOURCE,
        faces=(
            [{"type": "plane", "normal": [1, 0, 0], "point": [12, 4, 3]}],
            "Select one or more planes or cylinders parallel to the pull direction.",
        ),
        neutral=(
            {"type": "plane", "normal": [0, 0, 1], "point": [0, 0, 0]},
            "Fixed plane whose unit normal sets the pull direction.",
        ),
        angle_deg=(5, "0 < |angle| < 90 degrees. Positive removes material on the pull side."),
    ),
    "offset": _Recipe(
        "advanced",
        "Grow or shrink a solid by offsetting its faces.",
        _STOCK,
        source=_SOURCE,
        distance=(1, "Positive grows, negative shrinks. Magnitude must exceed 1e-6 mm."),
    ),
    "deform": _Recipe(
        "advanced",
        "Raise or dent a rectangular patch of a planar face.",
        _STOCK,
        source=_SOURCE,
        face=(_TOP, "Plane selector matching exactly one outward-facing plane."),
        center=([6, 4, 6], "XYZ center of the patch on the selected face."),
        x=([1, 0, 0], "Unit XYZ vector in the plane. Local Y is the outward normal cross X."),
        size=([4, 4], "Positive full [X, Y] lengths. Keep the patch clear of edges and holes."),
        height=(1, "Nonzero center displacement. Positive raises, negative dents."),
    ),
    "sheet_metal": _Recipe(
        "advanced",
        "Form a constant-width strip with parallel bends starting along +X.",
        width=(10, "Positive strip width along +Y."),
        thickness=(1, "Positive sheet thickness."),
        lengths=([12, 8], "At least two positive tangent-to-tangent leg lengths."),
        bends=(
            [{"angle_deg": 90, "inside_radius": 2}],
            "One per adjacent leg pair. Use a positive inside_radius and 0 < |angle_deg| <= 180.",
        ),
        k_factor=(0.4, "Neutral axis fraction of thickness from the inside, in [0, 1]."),
    ),
    "brep": _Recipe(
        "exchange",
        "Import one solid with `os-mech import part.step --out part.json` or "
        "`os-mech import part.brep --units mm --out part.json` for a millimetre BREP.",
        data=(None, "Canonical base64 of the imported ASCII OCCT V3 solid in mm."),
        sha256=(None, "64 lowercase hexadecimal digits computed over the decoded bytes."),
    ),
}


def describe_feature(op: str) -> dict:
    """Return a feature template and a buildable design, or import instructions for brep."""
    if model._name(op, "op") not in model.OPERATIONS:
        raise model.ModelError("unsupported_op", "op", "See capabilities.operations")
    recipe = _RECIPES[op]
    required = list(model.OPERATIONS[op])
    optional = [] if "frame" in required else ["frame"]
    optional.extend(_advanced_fields.OPTIONAL.get(op, ()))
    fields = {name: recipe.fields[name][1] for name in required}
    fields.update({name: _OPTIONS[name] for name in optional})
    feature = {"id": "part", "op": op}
    example = None
    if op != "brep":
        values = {name: recipe.fields[name][0] for name in required}
        example = {
            "schema": "os-mech/design/1",
            "units": "mm",
            "features": deepcopy([*recipe.operands, {**feature, **values}]),
            "result": feature["id"],
        }
    return {
        "schema": "os-mech/feature-description/1",
        "units": "mm",
        "op": op,
        "required": required,
        "optional": optional,
        "guide": recipe.guide,
        "guide_command": "os-mech guide " + recipe.guide,
        "summary": recipe.summary,
        "fields": fields,
        "template": {**feature, **dict.fromkeys(required)},
        "example": example,
    }
