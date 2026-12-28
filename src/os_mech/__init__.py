"""OS Mech, a headless mechanical design engine."""

from typing import TYPE_CHECKING

from .assembly import Assembly
from .audit import audit
from .batch import evaluate_batch
from .cache import FeatureCache
from .engine import Part, build, capabilities
from .errors import KernelError
from .exchange import compare_cad, edit_bore, import_cad, recognize
from .frames import Frame
from .impact import change_impact
from .isolation import IsolatedWorker, WorkerError
from .linkage import solve_linkage, trace_linkage
from .model import ModelError, loads
from .parameters import resolve_parameters
from .planning import check_tool, plan_assembly
from .project import compile_project, evaluate, explain, instantiate
from .references import catalog, resolve_reference
from .revisions import Revision, compare, revision
from .sections import material_intervals, section
from .sketch import solve_sketch
from .solids import array_frames, body_assembly, build_bodies
from .workspace import merge_designs, propose, rollback, workspace

if TYPE_CHECKING:
    from .observation import observe, pick


def __getattr__(name: str):
    # Construction and verification remain usable without loading the observer.
    if name in ("observe", "pick"):
        from . import observation

        return getattr(observation, name)
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")


__all__ = [
    "Assembly",
    "FeatureCache",
    "Frame",
    "IsolatedWorker",
    "KernelError",
    "ModelError",
    "Part",
    "Revision",
    "WorkerError",
    "array_frames",
    "audit",
    "body_assembly",
    "build",
    "build_bodies",
    "capabilities",
    "catalog",
    "change_impact",
    "check_tool",
    "compare",
    "compare_cad",
    "compile_project",
    "edit_bore",
    "evaluate",
    "evaluate_batch",
    "explain",
    "import_cad",
    "instantiate",
    "loads",
    "material_intervals",
    "merge_designs",
    "observe",
    "pick",
    "plan_assembly",
    "propose",
    "recognize",
    "resolve_parameters",
    "resolve_reference",
    "revision",
    "rollback",
    "section",
    "solve_linkage",
    "solve_sketch",
    "trace_linkage",
    "workspace",
]
