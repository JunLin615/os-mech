"""Close loops on the existing assembly tree at one pose or ordered driver samples."""

from . import _solve, constraints, engine, model
from . import _solve_diff as diff
from .assembly import Assembly
from .errors import KernelError
from .linkage_constraints import Bindings, compile_constraint
from .linkage_derivatives import RelativePose
from .parameters import resolve_parameters


def _positions(raw: object, path: str, params: dict, joints: dict, drivers: dict) -> dict:
    result = {}
    for name, value in model._object(raw, path).items():
        location = f"{path}.{name}"
        model._name(name, location)
        if name not in joints:
            raise model.ModelError("unknown_joint", location, f"No joint named {name!r}")
        if name in drivers:
            raise model.ModelError("driven_joint", location, "A seed cannot change a driver")
        number = model._number(value, location, params)
        low, high = joints[name]["limits"]
        if not low <= number <= high:
            raise model.ModelError("joint_limit", location, f"Coordinate outside [{low}, {high}]")
        result[name] = number
    return result


def _alternatives(variables: list[_solve.Variable]) -> list[list[float]]:
    def interpolate(var, fraction):
        value = (1 - fraction) * var.lower + fraction * var.upper
        return min(var.upper, max(var.lower, value))

    return [
        [interpolate(v, 0.5) for v in variables],
        [interpolate(v, 0.25) for v in variables],
        [interpolate(v, 0.75) for v in variables],
        [interpolate(v, 0.25 if i % 2 else 0.75) for i, v in enumerate(variables)],
        [interpolate(v, 0.75 if i % 2 else 0.25) for i, v in enumerate(variables)],
    ]


class _Linkage:
    def __init__(self, document: dict):
        self.doc = model._document(
            document,
            "",
            "os-mech/linkage/1",
            ("assembly", "constraints"),
            ("drivers", *constraints.OPTIONS),
        )
        try:
            self.assembly = Assembly(self.doc["assembly"])
        except model.ModelError as exc:
            path = "assembly" if exc.path == "$" else f"assembly.{exc.path}"
            raise model.ModelError(exc.code, path, str(exc)) from exc
        self.assembly_id = self.assembly.summary()["assembly_id"]
        self.bindings = Bindings(self.assembly)
        self.joints = self.bindings.joints
        if len(self.joints) > 256:
            raise model.ModelError(
                "solver_limit", "assembly.instances", "Expected at most 256 joints"
            )
        self.tolerance = model._number(
            self.doc.get("tolerance", 1e-7), "tolerance", {}, positive=True
        )

    def _problem(self, rules, drivers: dict, start: dict) -> constraints.Problem:
        variables = [
            _solve.Variable(name, start[name], *joint["limits"])
            for name, joint in self.joints.items()
            if name not in drivers
        ]

        def state(values):
            positions = {**drivers, **{v.name: x for v, x in zip(variables, values, strict=True)}}
            try:
                frames = self.assembly.frames({k: diff.real(v) for k, v in positions.items()})
            except KernelError as exc:
                raise _solve.Undefined(exc.code) from exc
            return RelativePose(positions, frames, self.bindings.tree, self.tolerance)

        def output(pose):
            return {
                "positions": pose.positions,
                "pose_id": engine._identity(
                    {"assembly_id": self.assembly_id, "positions": pose.positions}
                ),
                "frames": {name: frame.to_dict() for name, frame in pose.frames.items()},
            }

        geometric = any(r.data["kind"] not in ("ratio", "linear") for r in rules)
        nonlinear = (
            geometric and any(self.joints[v.name]["type"] == "revolute" for v in variables)
        ) or any(r.data["kind"] == "distance" and r.data["value"] > 0 for r in rules)
        return constraints.Problem(
            variables, rules, state, output, tangent=state, nonlinear=nonlinear
        )

    def solve(self, overrides: dict | None, previous: dict | None = None) -> dict:
        params = resolve_parameters(self.doc.get("parameters", {}), overrides)
        drivers = _positions(self.doc.get("drivers", {}), "drivers", params, self.joints, {})
        rules = [
            compile_constraint(obj, path, params, self.bindings)
            for obj, path in constraints.items(self.doc["constraints"])
        ]
        start = self.assembly.positions() if previous is None else previous
        problem = self._problem(rules, drivers, start)
        starts = []
        for seed, path in constraints.seeds(self.doc):
            changes = _positions(seed, path, params, self.joints, drivers)
            starts.append([changes.get(v.name, v.initial) for v in problem.variables])
        nonlinear = any(r.data["kind"] not in ("ratio", "linear") for r in rules)
        generated = _alternatives(problem.variables) if nonlinear else []
        report = problem.solve(self.doc, starts, generated)
        closure_rank = None
        if report["solved"]:
            # Releasing the drives measures mechanism mobility at the same pose.
            # The primary rank above concerns only the passive coordinates.
            if drivers:
                free = self._problem(rules, {}, report["positions"])
                try:
                    closure_rank = free.rank_at([v.initial for v in free.variables])
                except ArithmeticError:
                    pass  # The driven pose may be usable without a reliable full Jacobian.
            else:
                closure_rank = report["rank"]
        return {
            "schema": "os-mech/linkage-report/1",
            "units": "mm",
            "assembly_id": self.assembly_id,
            "parameters": params,
            "drivers": drivers,
            "structural_dof": len(self.joints),
            "closure_rank": closure_rank,
            "mobility": None if closure_rank is None else len(self.joints) - closure_rank,
            **report,
        }


def solve_linkage(document: dict, *, overrides: dict | None = None) -> dict:
    """Solve the passive coordinates at the requested driver inputs."""
    return _Linkage(document).solve(overrides)


def trace_linkage(document: dict, samples: list[dict]) -> dict:
    """Warm-start passive coordinates at ordered samples. No interval is certified."""
    entries = model._array(samples, "samples")
    mechanism = _Linkage(document)
    previous, results, restarts = None, [], []
    completed = 0
    for i, raw in enumerate(entries):
        overrides = model._object(raw, f"samples[{i}]")
        try:
            report = mechanism.solve(overrides, previous)
        except model.ModelError as exc:
            path = exc.path
            if path.startswith("overrides."):
                path = f"samples[{i}].{path.removeprefix('overrides.')}"
            raise model.ModelError(exc.code, path, f"Sample {i}: {exc}") from exc
        results.append(report)
        if not report["solved"]:
            break
        if previous is not None and report["selected_seed"] != 0:
            restarts.append(i)
        previous = report["positions"]
        completed += 1
    return {
        "schema": "os-mech/linkage-trace/1",
        "units": "mm",
        "status": results[-1]["status"],
        "assembly_id": mechanism.assembly_id,
        "coverage": "samples",
        "continuous_path_checked": False,
        "requested": len(entries),
        "completed": completed,
        "restarts": restarts,
        "samples": results,
    }
