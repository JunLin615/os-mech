"""Small bounded nonlinear least-squares problems, without a native dependency."""

import math
from collections.abc import Callable
from dataclasses import dataclass

Vector = list[float]
Matrix = list[Vector]
Function = Callable[[Vector], Vector]


class Undefined(ArithmeticError):
    """A residual cannot be evaluated at this trial point."""


@dataclass(frozen=True, slots=True)
class Variable:
    name: str
    initial: float
    lower: float = -math.inf
    upper: float = math.inf


@dataclass(slots=True)
class Result:
    x: Vector
    residuals: Vector | None
    jacobian: Matrix | None
    iterations: int
    reason: str

    @property
    def peak(self) -> float | None:
        return None if self.residuals is None else max(map(abs, self.residuals), default=0.0)


def _dot(a: Vector, b: Vector) -> float:
    return math.fsum(u * v for u, v in zip(a, b, strict=True))


def _evaluate(function: Function, x: Vector) -> Vector:
    if not all(map(math.isfinite, x)):
        raise Undefined("nonfinite_trial")
    residuals = function(x)
    if not math.isfinite(math.hypot(*residuals)):
        raise Undefined("nonfinite_residual")
    return residuals


def jacobian(
    function: Function, x: Vector, y: Vector, variables: list[Variable], periods: Vector
) -> Matrix:
    """Differentiate on the allowed side of limits and across periodic angle cuts."""
    rows = [[] for _ in y]
    if not rows:
        return rows
    for j, var in enumerate(variables):
        step = max(3e-6, 32 * math.ulp(x[j]))
        down, up = x[j] - var.lower, var.upper - x[j]
        offsets = (-step, step)
        if min(down, up) < step:
            # A first-order one-sided slope of a quadratic at a hard stop
            # would create a spurious Jacobian row at a dead centre.
            reach = min(20 * step, max(up, down))
            inside = reach if up > down else -reach
            offsets = (inside / 2, inside)
        samples = []
        for delta in offsets:
            value = min(var.upper, max(var.lower, x[j] + delta))
            if value != x[j] and (not samples or samples[0][0] != value):
                trial = x.copy()
                trial[j] = value
                try:
                    samples.append((value, _evaluate(function, trial)))
                except ArithmeticError:
                    continue
        if not samples:
            raise Undefined("undefined_derivative")
        if len(samples) == 1:
            samples.append((x[j], y))
        (a, low), (b, high) = samples
        for row, left, right, base, period in zip(rows, low, high, y, periods, strict=True):
            if a < x[j] < b or b == x[j]:
                delta = right - left
                derivative = (math.remainder(delta, period) if period else delta) / (b - a)
            else:
                # Extrapolate the two secants to the base point. Use the
                # represented offsets since rounding can make them uneven.
                da, db = a - x[j], b - x[j]
                u, v = left - base, right - base
                if period:
                    u, v = math.remainder(u, period), math.remainder(v, period)
                derivative = (db * (u / da) - da * (v / db)) / (db - da)
            if not math.isfinite(derivative):
                raise Undefined("nonfinite_derivative")
            row.append(derivative)
    return rows


def independence(rows: Matrix, width: int) -> tuple[list[bool], list[int]]:
    """Find independent rows and coordinates in the support of the local nullspace."""
    basis, independent = [], []
    for row in rows:
        length = math.hypot(*row)
        if length <= 1e-10:
            independent.append(False)
            continue
        unit = [value / length for value in row]
        # Reorthogonalize to keep large discrepancies in row scales from turning
        # a repeated dimension into an apparent independent equation.
        for _ in range(2):
            for vector in basis:
                projection = _dot(unit, vector)
                if projection:
                    unit = [v - projection * b for v, b in zip(unit, vector, strict=True)]
        length = math.hypot(*unit)
        independent.append(length > 1e-8)
        if independent[-1]:
            basis.append([v / length for v in unit])
    movable = [i for i in range(width) if math.fsum(vector[i] ** 2 for vector in basis) < 1 - 1e-12]
    return independent, movable


def _least_squares(rows: Matrix, rhs: Vector, damping: float) -> Vector:
    """QR of a diagonally damped system via Givens rotations, then back-substitution."""
    width = len(rows[0])
    triangle = [[0.0] * (width + 1) for _ in range(width)]
    for j, column in enumerate(zip(*rows, strict=True)):
        # Scaling by column norm keeps angles and lengths in comparable steps.
        triangle[j][j] = math.sqrt(damping) * max(1e-6, math.hypot(*column))
    for row, target in zip(rows, rhs, strict=True):
        work = [*row, target]
        for j, upper in enumerate(triangle):
            if not work[j]:
                continue
            diagonal = math.hypot(upper[j], work[j])
            cosine, sine = upper[j] / diagonal, work[j] / diagonal
            upper[j] = diagonal
            for k in range(j + 1, width + 1):
                a, b = upper[k], work[k]
                upper[k], work[k] = cosine * a + sine * b, cosine * b - sine * a
    step = [0.0] * width
    for j in reversed(range(width)):
        row = triangle[j]
        step[j] = (row[-1] - _dot(row[j + 1 : -1], step[j + 1 :])) / row[j]
    return step


def _trial(x: Vector, y: Vector, rows: Matrix, variables: list[Variable], damping: float) -> Vector:
    # If a variable hits a hard stop, re-solve for the remaining coordinates.
    # Just clipping an unconstrained step can strand a coupled joint at its limit.
    free = list(range(len(x)))
    trial = x.copy()
    while free:
        residual = [a - b for a, b in zip(trial, x, strict=True)]
        rhs = [-v - _dot(row, residual) for row, v in zip(rows, y, strict=True)]
        delta = _least_squares([[row[j] for j in free] for row in rows], rhs, damping)
        hit = None
        fraction = 1.0
        for j, d in zip(free, delta, strict=True):
            if not math.isfinite(d):
                raise Undefined("nonfinite_trial")
            var = variables[j]
            bound = var.upper if d > 0 else var.lower
            if d and (bound - x[j]) / d < fraction:
                fraction = (bound - x[j]) / d
                hit = j, bound
        if hit is None:
            for j, d in zip(free, delta, strict=True):
                trial[j] = min(variables[j].upper, max(variables[j].lower, x[j] + d))
            break
        j, trial_limit = hit
        trial[j] = trial_limit
        free.remove(j)
    return trial


def minimize(
    function: Function,
    initial: Vector,
    variables: list[Variable],
    periods: Vector,
    *,
    tolerance: float,
    max_iterations: int,
) -> Result:
    """Seek a local minimum, retaining a finite estimate when a trial fails."""
    x, y, rows, iteration = initial.copy(), None, None, 0
    damping = 1e-4
    try:
        y = _evaluate(function, x)
        for iteration in range(max_iterations + 1):
            rows = jacobian(function, x, y, variables, periods)
            peak = max(map(abs, y), default=0.0)
            # Polish a little beyond acceptance, so profile coordinates remain
            # useful to the solid modeler and rank is measured near the root.
            if peak <= min(tolerance, 1e-12):
                return Result(x, y, rows, iteration, "converged")
            loss = math.hypot(*y)
            reason = "iteration_limit" if iteration == max_iterations else "stationary"
            if iteration != max_iterations and x:
                while damping <= 1e12:
                    try:
                        trial = _trial(x, y, rows, variables, damping)
                        if trial == x:
                            break
                        residuals = _evaluate(function, trial)
                        if math.hypot(*residuals) < loss:
                            x, y, rows = trial, residuals, None
                            damping = max(1e-14, damping / 5)
                            break
                    except ArithmeticError:
                        pass  # Reject trial points outside the function's domain.
                    damping *= 10
                if rows is None:
                    continue
            if peak <= tolerance:
                reason = "converged"
            return Result(x, y, rows, iteration, reason)
    except Undefined as exc:
        return Result(x, y, None, iteration, str(exc))
    except (ArithmeticError, ValueError):
        return Result(x, y, None, iteration, "numeric_failure")
    raise AssertionError("Unreachable iteration state")
