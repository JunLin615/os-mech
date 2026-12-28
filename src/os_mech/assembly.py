"""Reusable parts, independent assembly checks and STEP exchange."""

from .engine import _identity, _versions
from .kinematics import Mechanism


class Assembly(Mechanism):
    """A fixed assembly definition. Supplying joint positions does not change its rest state."""

    def report(self, requirements: dict | None = None, *, positions: dict | None = None) -> dict:
        """Resolve a pose and evaluate only the requested pairs and paths."""
        from .motion import evaluate

        pose = self.positions(positions)
        summary = self.summary(pose)
        return {
            "schema": "os-mech/assembly-report/1",
            "units": "mm",
            "versions": _versions(),
            **summary,
            "pose_id": _identity({"assembly_id": summary["assembly_id"], "positions": pose}),
            **evaluate(self, requirements, pose),
        }

    def step_bytes(self, *, positions: dict | None = None) -> bytes:
        """Export the specified static pose. Preserve the input document for joint definitions."""
        from ._assembly_step import assembly_step_bytes

        return assembly_step_bytes(self, self.positions(positions))
