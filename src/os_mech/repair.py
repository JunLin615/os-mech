"""Find a small verified edit at fixed requirements, placement and operating pose."""

from .diagnosis import _run


def repair(
    document: dict, requirements: dict, study: dict, *, overrides=None, positions=None
) -> dict:
    """Find a small verified edit at fixed requirements, placement and operating pose."""
    return _run(document, requirements, study, overrides, positions, "repair")
