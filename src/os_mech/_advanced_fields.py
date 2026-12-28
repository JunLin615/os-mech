"""Dependency-free field registry shared by the parser and feature builders."""

OPERATIONS = {
    "spline_extrude": ("curves", "z", "height"),
    "spline_sweep": ("path", "radius"),
    "surface_thicken": ("surface", "thickness"),
    "sew": ("patches",),
    "guided_loft": ("rails",),
    "helix": ("radius", "wire_radius", "pitch", "turns"),
    "thread": ("profile", "pitch", "turns"),
    "draft": ("source", "faces", "neutral", "angle_deg"),
    "offset": ("source", "distance"),
    "deform": ("source", "face", "center", "x", "size", "height"),
    "sheet_metal": ("width", "thickness", "lengths", "bends", "k_factor"),
}

OPTIONAL = {
    "surface_thicken": ("trim",),
    "helix": ("hand",),
    "thread": ("hand",),
    "offset": ("join",),
    "sheet_metal": ("state", "holes"),
}
