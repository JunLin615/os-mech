"""OS Mech, a headless mechanical design engine."""

from typing import TYPE_CHECKING

from .advanced import curve_point, flat_pattern, helix_point, surface_point
from .assembly import Assembly
from .audit import audit
from .axial import axial_profile
from .batch import evaluate_batch
from .cache import FeatureCache
from .contacts import check_contacts
from .diagnosis import diagnose, sensitivity
from .engine import Part, build, can_allow_contact, capabilities
from .errors import KernelError
from .exchange import compare_cad, edit_bore, import_cad, recognize
from .frames import Frame
from .gauges import check_gauges
from .impact import change_impact
from .intervals import analyze_intervals
from .isolation import IsolatedWorker, WorkerError
from .linkage import solve_linkage, trace_linkage
from .model import ModelError, loads
from .operating import operating_envelope
from .optimization import optimize
from .parameters import resolve_parameters
from .planning import check_group_motion, check_tool, plan_assembly
from .probes import check_paths, probe_segments
from .project import compile_project, evaluate, explain, instantiate
from .recipes import describe_feature
from .references import catalog, resolve_reference
from .repair import repair
from .revisions import Revision, compare, revision
from .samples import example
from .sections import material_intervals, section
from .service import check_service
from .session import DesignSession, evaluate_series
from .sketch import solve_sketch
from .solids import array_frames, body_assembly, build_bodies
from .stations import run_stations
from .tasks import describe_task, guide, isolated_task, run_task
from .tolerances import tolerance_report
from .variation import robustness
from .workspace import merge_designs, propose, rollback, workspace

if TYPE_CHECKING:
    from . import kit as kit
    from .observation import observe, pick


def __getattr__(name: str):
    # Construction and verification remain usable without loading the observer.
    if name == "kit":
        from importlib import import_module

        return import_module(".kit", __name__)
    if name in ("observe", "pick"):
        from . import observation

        return getattr(observation, name)
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")


__all__ = [
    "Assembly",
    "DesignSession",
    "FeatureCache",
    "Frame",
    "IsolatedWorker",
    "KernelError",
    "ModelError",
    "Part",
    "Revision",
    "WorkerError",
    "analyze_intervals",
    "array_frames",
    "audit",
    "axial_profile",
    "body_assembly",
    "build",
    "can_allow_contact",
    "build_bodies",
    "capabilities",
    "catalog",
    "change_impact",
    "check_contacts",
    "check_gauges",
    "check_group_motion",
    "check_service",
    "check_paths",
    "check_tool",
    "compare",
    "compare_cad",
    "compile_project",
    "curve_point",
    "describe_task",
    "describe_feature",
    "diagnose",
    "edit_bore",
    "evaluate",
    "evaluate_batch",
    "evaluate_series",
    "example",
    "explain",
    "flat_pattern",
    "guide",
    "helix_point",
    "import_cad",
    "instantiate",
    "isolated_task",
    "kit",
    "loads",
    "material_intervals",
    "merge_designs",
    "observe",
    "operating_envelope",
    "optimize",
    "pick",
    "plan_assembly",
    "probe_segments",
    "propose",
    "recognize",
    "repair",
    "resolve_parameters",
    "resolve_reference",
    "revision",
    "robustness",
    "rollback",
    "run_stations",
    "run_task",
    "section",
    "sensitivity",
    "solve_linkage",
    "solve_sketch",
    "surface_point",
    "tolerance_report",
    "trace_linkage",
    "workspace",
]
