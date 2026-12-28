"""Compare fully verified alternatives by explicit objectives and return the observed frontier."""

from .diagnosis import _run


def optimize(
    document: dict, requirements: dict, study: dict, *, overrides=None, positions=None
) -> dict:
    """Compare fully verified alternatives by explicit objectives and return the observed frontier."""
    return _run(document, requirements, study, overrides, positions, "optimization")
