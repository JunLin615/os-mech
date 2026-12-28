"""Shared constraint validation, branch search and local mobility diagnostics."""

import math
from collections.abc import Callable, Iterator
from copy import deepcopy
from dataclasses import dataclass
from itertools import groupby
from typing import Any

from . import _solve, _solve_diff, model

OPTIONS = ("parameters", "seeds", "search_branches", "tolerance", "max_iterations")


def _sequence(value: object, path: str, limit: int) -> list | tuple:
    if type(value) not in (list, tuple):
        raise model.ModelError("invalid_type", path, "Expected an array")
    if len(value) > limit:
        raise model.ModelError("solver_limit", path, f"Expected at most {limit} entries")
    return value


def items(raw: object) -> Iterator[tuple[dict, str]]:
    seen = set()
    for i, entry in enumerate(_sequence(raw, "constraints", 512)):
        path = f"constraints[{i}]"
        obj = model._object(entry, path)
        seen.add(model._new_id(obj, path, seen))
        model._name(model._required(obj, "kind", path), f"{path}.kind")
        model._array(model._required(obj, "refs", path), f"{path}.refs")
        yield obj, path


def seeds(doc: dict) -> Iterator[tuple[dict, str]]:
    for i, raw in enumerate(_sequence(doc.get("seeds", []), "seeds", 32)):
        path = f"seeds[{i}]"
        yield model._object(raw, path), path


def refs(obj: dict, path: str, count: int) -> list:
    if len(obj["refs"]) != count:
        raise model.ModelError(
            "invalid_arity", f"{path}.refs", f"Expected {count} references for {obj['kind']}"
        )
    return list(obj["refs"])


@dataclass(frozen=True, slots=True)
class Constraint:
    data: dict
    units: tuple[str, ...]
    residual: Callable[[Any], tuple[float, ...]]
    period: float = 0.0


@dataclass(slots=True)
class Problem:
    """Convert domain objects to scalar equations and back at the solver boundary."""

    variables: list[_solve.Variable]
    constraints: list[Constraint]
    state: Callable[[_solve.Vector], Any]
    output: Callable[[Any], dict]
    tangent: Callable[[list[_solve_diff.Dual]], Any] | None = None
    nonlinear: bool = False

    def _evaluate(self, x: _solve.Vector) -> _solve.Vector:
        state = self.state(x)
        return [value for rule in self.constraints for value in rule.residual(state)]

    def _periods(self) -> _solve.Vector:
        return [rule.period for rule in self.constraints for _ in rule.units]

    def _derivative(self, x: _solve.Vector) -> _solve.Matrix:
        if self.tangent is None:
            return _solve.jacobian(
                self._evaluate, x, self._evaluate(x), self.variables, self._periods()
            )
        state = self.tangent(_solve_diff.variables(x))
        return [
            _solve_diff.row(value, len(x))
            for rule in self.constraints
            for value in rule.residual(state)
        ]

    def _independence(self, rows: _solve.Matrix) -> tuple[list[bool], list[int]]:
        blocks = [
            len(list(components))
            for rule in self.constraints
            for _, components in groupby(rule.units)
        ]
        return _solve.independence(rows, len(self.variables), blocks, nonlinear=self.nonlinear)

    def rank_at(self, x: _solve.Vector) -> int:
        return sum(self._independence(self._derivative(x))[0])

    def _diagnose(self, result: _solve.Result, tolerance: float) -> dict:
        variables = [var.name for var in self.variables]
        active = {}
        for var, x in zip(self.variables, result.x, strict=True):
            if x == var.lower or x == var.upper:
                active[var.name] = "lower" if x == var.lower else "upper"
        independent = rank = dof = movable = None
        if result.jacobian is not None:
            independent, free = self._independence(result.jacobian)
            rank = sum(independent)
            dof = len(variables) - rank
            movable = [variables[i] for i in free]

        checks, violated, redundant, start = [], [], [], 0
        for rule in self.constraints:
            end = start + len(rule.units)
            contribution = None if independent is None else sum(independent[start:end])
            residuals = None if result.residuals is None else result.residuals[start:end]
            status = "unknown"
            if residuals is not None:
                if max(map(abs, residuals)) > tolerance:
                    status = "fail"
                    violated.append(rule.data["id"])
                else:
                    status = "pass"
                    if contribution == 0:
                        redundant.append(rule.data["id"])
            checks.append(
                {
                    **deepcopy(rule.data),
                    "units": list(rule.units),
                    "residual": residuals,
                    "rank_added": contribution,
                    "status": status,
                }
            )
            start = end

        solved = result.reason == "converged"
        dependent = None if rank is None else start - rank
        if solved:
            status = "ok"
            diagnosis = "underconstrained" if dof else "fully_constrained"
            if redundant and not dof:
                diagnosis = "redundant"
        elif result.reason == "stationary" and violated and (dependent or active):
            # Conflict is local to this estimate. Other basins may still be feasible.
            status, diagnosis = "fail", "conflict"
        else:
            status, diagnosis = "unknown", result.reason
        return {
            "status": status,
            "solved": solved,
            "diagnosis": diagnosis,
            "variables": variables,
            "equations": start,
            "rank": rank,
            "dof": dof,
            "movable": movable,
            "dependent_equations": dependent,
            "overconstrained": bool(dependent and status == "fail"),
            "redundant": redundant if solved else [],
            "conflicts": violated if status == "fail" else [],
            "active_bounds": active,
            "max_residual": result.peak,
            "iterations": result.iterations,
            "constraints": checks,
        }

    def solve(self, doc: dict, explicit: list, generated: list) -> dict:
        if len(self.variables) > 256:
            raise model.ModelError("solver_limit", "$", "Expected at most 256 scalar variables")
        tolerance = model._number(doc.get("tolerance", 1e-7), "tolerance", {}, positive=True)
        limit = doc.get("max_iterations", 80)
        if type(limit) is not int or not 1 <= limit <= 256:
            raise model.ModelError(
                "invalid_number", "max_iterations", "Expected 1 to 256 iterations"
            )
        search = doc.get("search_branches", True)
        if type(search) is not bool:
            raise model.ModelError("invalid_type", "search_branches", "Expected a Boolean")

        solutions, roots, attempts = [], [], []
        primary = [var.initial for var in self.variables]
        starts = [primary, *explicit]
        if search:
            starts.extend(seed for seed in generated if seed not in starts)
        chosen, best = None, math.inf
        for index, initial in enumerate(starts):
            if index > len(explicit) and solutions and solutions[0]["dof"]:
                break  # An entire local family is already known.
            if not all(map(math.isfinite, initial)):
                continue  # An optional reflected seed overflowed.
            result = _solve.minimize(
                self._evaluate,
                initial,
                self.variables,
                self._periods(),
                tolerance=tolerance,
                max_iterations=limit,
                derivative=self._derivative if self.tangent is not None else None,
            )
            payload, error = None, None
            if result.reason == "converged":
                try:
                    payload = self.output(self.state(result.x))
                except model.ModelError as exc:
                    result.reason = exc.code
                    error = {"code": exc.code, "path": exc.path, "message": str(exc)}
                except ArithmeticError:
                    result.reason = "numeric_failure"

            attempts.append(
                {
                    "seed": index,
                    "reason": result.reason,
                    "iterations": result.iterations,
                    "max_residual": result.peak,
                }
            )
            if payload is not None:
                if not any(math.dist(result.x, root) <= 10 * tolerance for root in roots):
                    diagnosis = self._diagnose(result, tolerance)
                    roots.append(result.x)
                    solutions.append(
                        {
                            "seed": index,
                            "rank": diagnosis["rank"],
                            "dof": diagnosis["dof"],
                            "max_residual": result.peak,
                            **payload,
                        }
                    )
                    if len(solutions) == 1:
                        chosen = {**diagnosis, "selected_seed": index, **deepcopy(payload)}
            elif not solutions and (
                chosen is None or result.peak is not None and result.peak < best
            ):
                best = math.inf if result.peak is None else result.peak
                chosen = {
                    **self._diagnose(result, tolerance),
                    "selected_seed": index,
                    "estimate": {v.name: x for v, x in zip(self.variables, result.x, strict=True)},
                }
                if error:
                    chosen["error"] = error

        return {
            **chosen,
            "tolerance": tolerance,
            "ambiguous": len(solutions) > 1,
            "solutions": solutions,
            "attempts": attempts,
        }
