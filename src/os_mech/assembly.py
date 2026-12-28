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

    def check_paths(self, packet, roles, *, positions=None, accelerate=True) -> dict:
        """Check a finite path manifest against explicitly tagged obstacles at one pose."""
        from .probes import check_paths

        return check_paths(self, packet, roles, positions=positions, accelerate=accelerate)

    def probe_segments(self, segments, *, instances=None, positions=None, accelerate=True) -> dict:
        """Measure material intervals on named world-space segments."""
        from .probes import probe_segments

        return probe_segments(
            self, segments, instances=instances, positions=positions, accelerate=accelerate
        )

    def analyze_intervals(self, request, *, positions=None) -> dict:
        """Reduce directed spans and measure the specified material and gaps."""
        from .intervals import analyze_intervals

        return analyze_intervals(self, request, positions=positions)

    def check_service(self, plan, *, positions=None) -> dict:
        """Follow a service sequence, tracking the installed inventory."""
        from .service import check_service

        return check_service(self, plan, positions=positions)

    def check_contacts(self, contacts, *, positions=None) -> dict:
        """Require positive contact, including optional local support stations."""
        from .contacts import check_contacts

        return check_contacts(self, contacts, positions=positions)

    def check_gauges(self, gauges, *, positions=None, accelerate=True) -> dict:
        """Check temporary gauge solids against one pose without changing the assembly."""
        from .gauges import check_gauges

        return check_gauges(self, gauges, positions=positions, accelerate=accelerate)

    def check_group_motion(self, request, *, positions=None) -> dict:
        """Check rigid insertion or removal of a declared set of occurrences."""
        from .planning import check_group_motion

        return check_group_motion(self, request, positions=positions)

    def step_bytes(self, *, positions: dict | None = None) -> bytes:
        """Export the specified static pose. Preserve the input document for joint definitions."""
        from ._assembly_step import assembly_step_bytes

        return assembly_step_bytes(self, self.positions(positions))
