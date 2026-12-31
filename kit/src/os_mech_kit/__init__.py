"""Hardware and manufacturing tools bundled with OS Mech."""

from ._base import VERSION as __version__
from ._data import catalog
from .access import machining_access
from .api import capabilities, example, guide, run
from .drawing import annotate
from .drivers import driver_access, hex_driver
from .hardware import hardware
from .holes import cut_hole, hole_tool
from .joint import fastener_group, fastener_joint
from .materials import expansion, mass, material, thermal_gap
from .processes import process_check
from .tapped import tapped_joint
from .threads import thread, thread_pair, thread_solid

__all__ = [
    "__version__",
    "annotate",
    "capabilities",
    "catalog",
    "cut_hole",
    "driver_access",
    "example",
    "expansion",
    "fastener_group",
    "fastener_joint",
    "guide",
    "hardware",
    "hex_driver",
    "hole_tool",
    "machining_access",
    "mass",
    "material",
    "process_check",
    "run",
    "tapped_joint",
    "thermal_gap",
    "thread",
    "thread_pair",
    "thread_solid",
]
