"""Separate nominal camera register from a rear-barrel clearance check."""

from __future__ import annotations

import json

from os_mech import audit

from os_mech_kit import thread_pair


def cylinder(inner, outer, start, end):
    return {
        "schema": "os-mech/design/1",
        "units": "mm",
        "result": "body",
        "features": [
            {
                "id": "body",
                "op": "revolve",
                "profile": [[inner, start], [outer, start], [outer, end], [inner, end]],
            }
        ],
    }


def camera(spacer_mm=5, barrel_radius_mm=8):
    # Position the camera's shoulder at Z=0 and the lens shoulder at Z=spacer_mm.
    # Bore, rear protrusion and clearance limits are independent fixture choices.
    register = thread_pair("C", "CS", spacer_mm=spacer_mm)
    body = cylinder(8.5, 18, -10, 0)
    barrel = cylinder(0, barrel_radius_mm, spacer_mm - 9, spacer_mm)
    access = audit(
        body,
        {
            "schema": "os-mech/audit/1",
            "units": "mm",
            "required": ["keepouts"],
            "regions": [{"id": "rear", "kind": "keep_empty", "region": barrel, "minimum_mm": 0.3}],
        },
    )
    return {"register": register, "barrel": access}


if __name__ == "__main__":
    print(json.dumps(camera(), allow_nan=False, sort_keys=True))
