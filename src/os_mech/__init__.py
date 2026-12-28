"""OS Mech, a headless mechanical design engine."""

from typing import TYPE_CHECKING

from .assembly import Assembly
from .batch import evaluate_batch
from .cache import FeatureCache
from .engine import Part, build, capabilities
from .errors import KernelError
from .frames import Frame
from .isolation import IsolatedWorker, WorkerError
from .model import ModelError, loads
from .parameters import resolve_parameters
from .project import compile_project, evaluate, explain, instantiate
from .revisions import Revision, compare, revision
from .sections import material_intervals, section
from .solids import array_frames, body_assembly, build_bodies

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
    "body_assembly",
    "build",
    "build_bodies",
    "capabilities",
    "compare",
    "compile_project",
    "evaluate",
    "evaluate_batch",
    "explain",
    "instantiate",
    "loads",
    "material_intervals",
    "observe",
    "pick",
    "resolve_parameters",
    "revision",
    "section",
]
