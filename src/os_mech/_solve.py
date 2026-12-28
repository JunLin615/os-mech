"""Small bounded nonlinear least-squares problems, without a native dependency."""

import math
from collections.abc import Callable
from dataclasses import dataclass

from ._solve_diff import Gradient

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


def _resolution_limited(x: Vector, y: Vector, rows: Matrix, tolerance: float) -> bool:
    """Can coordinate rounding account for all remaining violations?"""
    for residual, row in zip(y, rows, strict=True):
        if abs(residual) > tolerance:
            spacing = math.fsum(abs(d) * math.ulp(v) for d, v in zip(row, x, strict=True))
            if abs(residual) > 2 * spacing:
                return False
    return True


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


def independence(
    rows: Matrix, width: int, blocks: list[int] | None = None, *, nonlinear: bool = False
) -> tuple[list[bool], list[int]]:
    """Find independent scalar equations, pivoting within vector constraints."""
    basis, independent = [], [False] * len(rows)
    threshold = 512 * math.ulp(1.0) * max(1, width)
    # Near a fold the residual varies quadratically with displacement. Solving
    # it to floating-point precision still leaves a first-order uncertainty of
    # order sqrt(epsilon) in the tangent. Keep the tighter floor for affine
    # systems, whose exact small gain cannot be explained by such curvature.
    rank_floor = 8 * math.sqrt(math.ulp(1.0)) if nonlinear else threshold
    start = 0
    for size in blocks if blocks is not None else [1] * len(rows):
        # Keep XYZ components of the same residual on a common scale. Row-wise
        # normalization can magnify a near-zero projection after a rigid tilt.
        end = start + size
        scale = max(math.hypot(*row) for row in rows[start:end])
        if scale:
            remaining = {i: [value / scale for value in rows[i]] for i in range(start, end)}
            noise = dict.fromkeys(remaining, 0.0)
            while remaining and len(basis) < width:
                # Modified Gram-Schmidt with reorthogonalization. Process named
                # constraints in input order, but choose the best component first.
                for index, vector in remaining.items():
                    for _ in range(2):
                        for unit, bound in basis:
                            projection = _dot(vector, unit)
                            if projection:
                                noise[index] += abs(projection) * bound
                                vector = [
                                    a - projection * b for a, b in zip(vector, unit, strict=True)
                                ]
                    remaining[index] = vector
                length, index = max((math.hypot(*v), i) for i, v in remaining.items())
                if length <= rank_floor:
                    break
                # Test the remaining direction against both the uncertainty
                # of the removed motion and the row's own projected errors.
                # Cancellation in one joint should not erase a weak gain in
                # a different joint.
                unit = [v / length for v in remaining.pop(index)]
                row = rows[index]
                if isinstance(row, Gradient):
                    noise[index] += (
                        math.fsum(abs(unit[j]) * error for j, error in row.uncertainty.items())
                        / scale
                    )
                if length <= noise[index]:
                    continue
                independent[index] = True
                basis.append((unit, noise[index] / length))
        start = end
    movable = []
    if len(basis) < width:
        # Project a unit coordinate onto the nullspace without subtracting
        # two nearly equal squared norms for weakly mobile coordinates.
        for i in range(width):
            residual = [
                (1.0 if i == j else 0.0) - math.fsum(row[i] * row[j] for row, _ in basis)
                for j in range(width)
            ]
            if math.hypot(*residual) > threshold:
                movable.append(i)
    return independent, movable


def _least_squares(rows: Matrix, rhs: Vector, damping: float) -> Vector:
    """QR of a diagonally damped system via Givens rotations, then back-substitution."""
    width = len(rows[0])
    triangle = [[0.0] * (width + 1) for _ in range(width)]
    for j, column in enumerate(zip(*rows, strict=True)):
        # Scaling by column norm keeps angles and lengths in comparable steps.
        length = math.hypot(*column)
        triangle[j][j] = math.sqrt(damping) * (length if length else 1.0)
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
    derivative: Callable[[Vector], Matrix] | None = None,
) -> Result:
    """Seek a local minimum, retaining a finite estimate when a trial fails."""
    x, y, rows, iteration = initial.copy(), None, None, 0
    damping = 1e-4
    try:
        y = _evaluate(function, x)
        for iteration in range(max_iterations + 1):
            rows = derivative(x) if derivative else jacobian(function, x, y, variables, periods)
            peak = max(map(abs, y), default=0.0)
            # Polish a little beyond acceptance, so profile coordinates remain
            # useful to the solid modeler and rank is measured near the root.
            polishing = peak <= min(tolerance, 1e-12)
            if peak == 0 or (polishing and derivative is None):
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
                    if polishing:
                        break  # A further reduction is already below the requested tolerance.
                    damping *= 10
                if rows is None:
                    continue
            if peak <= tolerance:
                reason = "converged"
            elif reason == "stationary" and _resolution_limited(x, y, rows, tolerance):
                reason = "coordinate_precision"
            return Result(x, y, rows, iteration, reason)
    except Undefined as exc:
        return Result(x, y, None, iteration, str(exc))
    except (ArithmeticError, ValueError):
        return Result(x, y, None, iteration, "numeric_failure")
    raise AssertionError("Unreachable iteration state")
