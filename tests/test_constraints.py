"""Check numeric behavior separately from geometry and JSON parsing."""

import math

import pytest

from os_mech import _solve
from os_mech.constraints import Constraint, Problem


def solve(function, initial, *, limits=None, periods=None, tolerance=1e-9, iterations=80):
    limits = limits or [(-math.inf, math.inf)] * len(initial)
    variables = [_solve.Variable(str(i), value, *limits[i]) for i, value in enumerate(initial)]
    return _solve.minimize(
        function,
        initial,
        variables,
        periods or [0.0] * len(function(initial)),
        tolerance=tolerance,
        max_iterations=iterations,
    )


def test_nonlinear_badly_scaled_rosenbrock():
    def equations(x):
        a, b = x
        return [10 * (b - a * a), 1 - a]

    result = solve(equations, [-1.2, 1])
    assert result.reason == "converged"
    assert result.x == pytest.approx([1, 1])
    assert result.peak < 1e-9


def test_hard_stop_requires_resolving_the_remaining_variables():
    result = solve(lambda x: [sum(x) - 8], [0, 0], limits=[(0, 1), (0, 9)])
    assert result.reason == "converged"
    assert result.x == pytest.approx([1, 7])
    assert _solve.independence(result.jacobian, 2) == ([True], [0, 1])


def test_cyclic_angle_cut_and_limit_are_differentiable_locally():
    result = solve(
        lambda x: [math.remainder(x[0] - 180, 360)], [0], limits=[(0, 180)], periods=[360]
    )
    assert result.reason == "converged"
    assert result.x == pytest.approx([180])
    assert result.jacobian[0] == pytest.approx([1.0])


@pytest.mark.parametrize("start, bounds", [(0, (0, 5)), (0, (-5, 0)), (0, (0, 1e-8))])
def test_second_order_limit_derivatives_stay_in_bounds(start, bounds):
    def evaluate(x):
        assert bounds[0] <= x[0] <= bounds[1]
        return [x[0] ** 2, x[0] + 3 * x[0] ** 2]

    result = solve(evaluate, [start], limits=[bounds])
    assert result.jacobian[0] == pytest.approx([0], abs=1e-12)
    assert result.jacobian[1] == pytest.approx([1], abs=1e-12)


def test_repeated_rows_at_different_scales_preserve_the_same_motion():
    rows = [[0, 1, 1], [0, 1000000, 1000000], [1, 0, 0], [2, 3, 3], [0, 0, 0]]
    assert _solve.independence(rows, 3) == ([True, False, True, False, False], [1, 2])
    assert _solve.independence([], 2) == ([], [0, 1])


def test_small_iteration_budget_is_inconclusive():
    result = solve(lambda x: [x[0] ** 2 - 2], [100], iterations=1)
    assert result.reason == "iteration_limit"
    assert result.peak > 1


def test_indeterminate_and_nonfinite_evaluations_do_not_escape():
    def undefined(x):
        raise _solve.Undefined("test_domain")

    result = solve(undefined, [0], periods=[0])
    assert result.reason == "test_domain"
    assert result.residuals is result.peak is None
    assert solve(lambda x: [math.inf], [0]).reason == "nonfinite_residual"


def test_stationary_inconsistent_solution_is_local_and_has_no_usable_payload():
    constraints = [
        Constraint({"id": "left"}, ("mm",), lambda x: (x[0],)),
        Constraint({"id": "right"}, ("mm",), lambda x: (x[0] - 10,)),
    ]
    p = Problem([_solve.Variable("x", 0)], constraints, lambda x: x, lambda x: {"pose": x})
    report = p.solve({}, [], [])
    assert report["status"] == "fail"
    assert report["diagnosis"] == "conflict"
    assert report["conflicts"] == ["left", "right"]
    assert report["overconstrained"] and report["redundant"] == []
    assert report["rank"] == 1 and report["dof"] == 0
    assert report["estimate"]["x"] == pytest.approx(5)
    assert report["solutions"] == [] and "pose" not in report


def test_no_variables_still_checks_every_constraint():
    constraints = [Constraint({"id": "stop"}, ("mm",), lambda x: (3.0,))]
    report = Problem([], constraints, lambda x: x, lambda x: {}).solve({}, [], [])
    assert report["status"] == "fail"
    assert report["rank"] == report["dof"] == 0
    assert report["conflicts"] == ["stop"]


def test_unconstrained_model_preserves_the_seed():
    report = Problem([_solve.Variable("slide", 2)], [], lambda x: x, lambda x: {"pose": x}).solve(
        {}, [], []
    )
    assert report["status"] == "ok" and report["solved"]
    assert report["rank"] == 0 and report["dof"] == 1
    assert report["movable"] == ["slide"] and report["pose"] == [2]


def test_distinct_converged_solutions_keep_seed_order_and_detached_output():
    p = Problem(
        [_solve.Variable("x", 3)],
        [Constraint({"id": "square"}, ("mm",), lambda x: (x[0] * x[0] - 4,))],
        lambda x: x,
        lambda x: {"pose": x},
    )
    report = p.solve({}, [[4], [-3]], [[-4]])
    assert report["ambiguous"]
    assert [s["pose"][0] for s in report["solutions"]] == pytest.approx([2, -2])
    assert [s["seed"] for s in report["solutions"]] == [0, 2]
    report["pose"][0] = 0
    assert report["solutions"][0]["pose"][0] == pytest.approx(2)
