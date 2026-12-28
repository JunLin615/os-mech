"""OS Mech, a headless mechanical design engine."""

from .assembly import Assembly
from .engine import Part, build, capabilities
from .errors import KernelError
from .frames import Frame
from .model import ModelError, loads
from .revisions import Revision, compare, revision
from .sections import material_intervals, section

__all__ = [
    "Assembly",
    "Frame",
    "KernelError",
    "ModelError",
    "Part",
    "Revision",
    "build",
    "capabilities",
    "compare",
    "loads",
    "material_intervals",
    "revision",
    "section",
]
