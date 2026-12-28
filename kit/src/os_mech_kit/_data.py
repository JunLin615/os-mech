"""A few public dimensional examples. Revisions are independent of the package."""

from copy import deepcopy

from ._base import digest, packet

REVISIONS = {"threads": "1", "hardware": "1", "materials": "1", "processes": "1"}

INCH_MM = 25.4
INCH_SOURCE = "https://www.nist.gov/pml/owm/si-units-length"
PILOTS = "https://guhring.com/media/support/Decimal-Equivalents-drill-sizes-and-popular-tap-drill-sizes.pdf"
UN = "https://guhring.com/media/catalogs/wjpuzz2oxp3.pdf#page=7"
MOUNTS = "https://www.edmundoptics.com/knowledge-center/application-notes/imaging/lens-mounts/"
M6_SEAT = {
    "diameter_mm": 6.6,
    "mouth_mm": 11,
    "recess_mm": 6.5,
    "source": "https://us.misumi-ec.com/pdf/fa/2010/p1445.pdf#page=1",
}

THREADS = {
    key: {"major_mm": d, "pitch_mm": p, "pilot_mm": pilot, "source": PILOTS}
    for key, d, p, pilot in [
        ("M2x0.4", 2, 0.4, 1.6),
        ("M3x0.5", 3, 0.5, 2.5),
        ("M4x0.7", 4, 0.7, 3.3),
        ("M5x0.8", 5, 0.8, 4.2),
        ("M6x1", 6, 1, 5),
        ("M6x0.75", 6, 0.75, 5.25),
        ("M8x1.25", 8, 1.25, 6.75),
        ("M10x1.5", 10, 1.5, 8.5),
    ]
}
THREADS.update(
    {
        "1/4-20 UNC": {"major_in": 0.25, "tpi": 20, "pilot_mm": 0.2010 * INCH_MM, "source": UN},
        "1/4-28 UNF": {"major_in": 0.25, "tpi": 28, "pilot_mm": 0.2130 * INCH_MM, "source": UN},
        "SM1": {
            "major_in": 1.035,
            "tpi": 40,
            "source": "https://www.thorlabs.com/catalogPages/203.pdf#page=1",
        },
        "C": {"major_in": 1, "tpi": 32, "register_mm": 17.526, "source": MOUNTS},
        "CS": {"major_in": 1, "tpi": 32, "register_mm": 12.526, "source": MOUNTS},
        "S": {"major_mm": 12, "pitch_mm": 0.5, "source": MOUNTS},
        "T": {
            "major_mm": 42,
            "pitch_mm": 0.75,
            "source": "https://www.edmundoptics.com/f/kinematic-c-thread-and-t-thread-optical-mounts/13404/",
        },
        "TFL": {"major_mm": 35, "pitch_mm": 0.75, "register_mm": 17.526, "source": MOUNTS},
        "TFL-II": {"major_mm": 48, "pitch_mm": 0.75, "register_mm": 17.526, "source": MOUNTS},
    }
)
ALIASES = {
    **{key.split("x")[0]: key for key in THREADS if key.startswith("M") and key != "M6x0.75"},
    **{key + suffix: key for key in ("C", "CS", "S", "T") for suffix in ("-mount", "-Mount")},
    "M6x1.0": "M6x1",
    "1/4-20": "1/4-20 UNC",
    "1/4-28": "1/4-28 UNF",
}

HARDWARE = {
    "M6-cap": {
        "kind": "cap_screw",
        "designation": "M6x1",
        "length_mm": 20,
        "head_mm": 10,
        "head_height_mm": 6,
        "socket_af_mm": 5,
        "source": "https://www.fabory.com/en_BE/hexagon-socket-head-cap-screw-din-912-steel-plain-8-8-m6x20/p/07060060020",
    },
    "M6-flat": {
        "kind": "flat_screw",
        "designation": "M6x1",
        "length_mm": 20,
        "head_mm": 12,
        "angle_deg": 90,
        "source": "https://www.accu.co.uk/countersunk-socket-head-screws/495114-SSK-M6-20-10-9-Z",
    },
    "M6-nut": {
        "kind": "nut",
        "designation": "M6x1",
        "af_mm": 10,
        "height_mm": 5.2,
        "source": "https://www.accu.co.uk/hexagon-nuts/766506-NUT951M6C",
    },
    "M6-washer": {
        "kind": "washer",
        "bore_mm": 6.4,
        "outer_mm": 12,
        "height_mm": 1.6,
        "source": "https://www.fabory.com/en_BE/plain-washer%2C-chamfered-din-125-1b-steel-plain-140-hv-m6/p/38160060001",
    },
    "608": {
        "kind": "bearing",
        "bore_mm": 8,
        "outer_mm": 22,
        "height_mm": 7,
        "source": "https://eshop.ntn-snr.com/en/product/608-NTN/608",
    },
    "LCM095G-03-S": {
        "kind": "spring",
        "outer_mm": 11.99,
        "wire_mm": 0.94,
        "free_mm": 19,
        "solid_mm": 4.55,
        "rate_n_mm": 1.874,
        "turns": 4.66,
        "source": "https://www.leespring.com/product/compression-spring-lcm095g03s-stainless-steel",
    },
}

MATERIALS = {
    "6061": {
        "stock": "Kaiser Aluminum 6061 tube and pipe",
        "density_kg_m3": 2700,
        "cte_um_m_k": 23.6,
        "interval_c": [20, 100],
        "source": "https://online.kaiseraluminum.com/depot/PublicProductInformation/Document/1011/Kaiser_Aluminum_Soft_Alloy_Tube.pdf#page=13",
    },
    "steel-plate": {
        "stock": "bauforumstahl structural steel heavy plate",
        "density_kg_m3": 7850,
        "cte_um_m_k": 12,
        "interval_c": None,
        "source": "https://bauforumstahl.de/wp-content/uploads/2024/02/Structural-Steel-Heavy-Plates-EPD-BFS-20230270-IBG1-EN.pdf#page=3",
    },
    "304L": {
        "stock": "Alleima Sanmac 304/304L bar",
        "density_kg_m3": 7900,
        "cte_um_m_k": 16.5,
        "interval_c": [30, 100],
        "source": "https://www.alleima.com/en/technical-center/material-datasheets/bar-and-hollow-bar/bar/sanmac-304304l/",
    },
    "POM-C": {
        "stock": "Ensinger TECAFORM AH natural, longitudinal",
        "density_kg_m3": 1410,
        "cte_um_m_k": 130,
        "interval_c": [23, 60],
        "source": "https://www.ensingerplastics.com/en-gb/shapes/acetal-tecaform-ah-natural",
    },
}

PROCESS_SOURCES = {
    "cnc": "https://www.protolabs.com/en-gb/resources/guides-and-trend-reports/cnc-machining-designing-for-speed/",
    "milling": "https://www.protolabs.com/resources/design-tips/mastering-complex-features-on-machined-parts/",
    "turning": "https://www.protolabs.com/services/cnc-machining/cnc-turning/design-guidelines/",
    "fdm": "https://help.prusa3d.com/article/modeling-with-3d-printing-in-mind_164135",
}


def catalog():
    """Return a fresh snapshot. Source facts and user-defined limits have distinct owners."""
    data = deepcopy(
        {
            "revisions": REVISIONS,
            "threads": THREADS,
            "aliases": ALIASES,
            "hardware": HARDWARE,
            "materials": MATERIALS,
            "processes": PROCESS_SOURCES,
            "pilot_source": PILOTS,
            "inch_to_mm": INCH_MM,
            "inch_source": INCH_SOURCE,
            "M6_seat": M6_SEAT,
        }
    )
    return packet("catalog", **data, catalog_id=digest(data))
