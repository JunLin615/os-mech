"""Replay tapped stacks in the installed reducer and chassis, including physical controls."""

from copy import deepcopy
from math import isclose

from os_mech_kit import hex_driver, tapped_joint

from os_mech import Assembly, Frame


def _expect(what, actual, expected):
    if actual != expected:
        raise ValueError(f"{what}: expected {expected!r}, got {actual!r}")


def _near(what, actual, expected):
    if actual is None or not isclose(actual, expected, abs_tol=1e-7, rel_tol=0):
        raise ValueError(f"{what}: expected {expected} mm, got {actual!r}")


def _summary(row):
    return {
        "status": row["status"],
        "assembly_id": row["assembly_id"],
        "pose_id": row["pose_id"],
        "criteria_id": row["criteria_id"],
        "interval_query_id": row["intervals"]["query_id"],
        "stack": row["stack_status"],
        "driver": row["driver"]["status"],
        "reference": row["reference"]["status"],
        "layers": row["layers"],
        "bearing_mm": [s.get("station_mm") for s in row["seats"]],
        "shank_end_mm": row["shank"]["end_mm"],
        "tip_mm": row["shank"]["tip_mm"],
        "bore_mm": [row["bore"]["start_mm"], row["bore"]["end_mm"]],
        "effective_mm": row["engagement"]["effective_mm"],
        "bottom": row["bottom"],
        "failed": [c["kind"] for c in row["checks"] if c["status"] == "fail"],
    }


def _reducer(doc):
    options = dict(
        screw="retainer",
        layers=["seat", "crank"],
        receiver="pinion",
        seat_radii_mm=[2.7, 5, 5],
        external="M4",
        internal="M4",
        thread_depth_mm=11,
        end="blind",
        minimum_engagement_mm=6,
        maximum_radial_gap_mm=0.03,
        wall_mm=0.16,
        minimum_bottom_clearance_mm=0.5,
    )
    short = tapped_joint(Assembly(doc), **options)
    _expect("12 mm retainer", short["status"], "pass")
    _near("washer", short["layers"][0]["thickness_mm"], 1.5)
    _near("crank", short["layers"][1]["thickness_mm"], 7)
    _near("shoulder", short["seats"][-1]["station_mm"], 8.5)
    _near("keyed boss", short["bore"]["start_mm"], 1.7)
    _near("retainer engagement", short["engagement"]["effective_mm"], 10.3)
    _near("retainer floor gap", short["bottom"]["clearance_mm"], 0.7)

    longer = deepcopy(doc)
    next(i for i in longer["instances"] if i["id"] == "retainer")["part"] = "cap"
    fault = tapped_joint(Assembly(longer), **options)
    _expect("same limits", fault["criteria_id"], short["criteria_id"])
    _expect("16 mm retainer", fault["status"], "fail")
    _expect("bottom evidence", fault["bottom"]["reason"], "bottomed")
    _near("retainer overshoot", fault["bottom"]["clearance_mm"], -3.3)
    return {"status": "pass", "short": _summary(short), "long": _summary(fault)}


def _chassis(doc):
    scene = Assembly(doc)
    criteria = dict(
        external="M3",
        internal="M3",
        seat_radii_mm=[2.15, 2.15],
        minimum_engagement_mm=4,
        maximum_radial_gap_mm=0.03,
        wall_mm=0.12,
    )
    cap_options = dict(
        **criteria,
        screw="cap1",
        layers=["hood"],
        receiver="tie1",
        end="blind",
        thread_depth_mm=9,
        minimum_bottom_clearance_mm=0.5,
    )
    cap = tapped_joint(scene, **cap_options)
    _expect("hood cap", cap["status"], "pass")
    _near("full-diameter length", cap["shank"]["end_mm"], 5.8)
    _near("physical tip", cap["shank"]["tip_mm"], 6)
    _near("cap engagement", cap["engagement"]["effective_mm"], 4.3)
    _near("cap floor gap", cap["bottom"]["clearance_mm"], 4.5)
    lifted = tapped_joint(scene, **cap_options, positions={"cap1": 0.05})
    _expect("same limits", lifted["criteria_id"], cap["criteria_id"])
    _expect("raised cap", lifted["status"], "fail")
    _expect("lost head contact", lifted["seats"][0]["status"], "fail")
    _near("head opening", lifted["seats"][0]["maximum_gap_mm"], 0.05)

    # Local -Z of this cap points along world +Y. No custom screw substitution.
    jack = tapped_joint(
        scene,
        **criteria,
        screw="jackA1",
        layers=["tray"],
        receiver="port_A",
        end="through",
        thread_depth_mm=5,
    )
    _expect("jack through", jack["status"], "pass")
    _near("jack engagement", jack["engagement"]["effective_mm"], 4.3)
    _expect("through clearance", jack["bottom"]["clearance_mm"], None)
    _near("jack tip before exit", jack["bottom"]["projection_mm"], -0.5)

    driver = hex_driver(
        2.45, 45, 18, 55, tip_length_mm=3, extension_mm=4, frame=Frame(origin=(0, 0, 1.75))
    )["design"]
    item = dict(
        name="M3x6",
        source="chassis envelope control",
        kind="cap_screw",
        designation="M3",
        length_mm=6,
        head_mm=5.5,
        head_height_mm=3,
        socket_af_mm=2.5,
    )
    envelope = tapped_joint(
        scene,
        **cap_options,
        driver=dict(design=driver, travel_mm=4),
        reference=dict(item=item, socket_depth_mm=1.5),
    )
    _expect("chamfered stack", envelope["stack_status"], "pass")
    _expect("final four mm", envelope["driver"]["status"], "pass")
    _expect("plain envelope", envelope["reference"]["status"], "fail")
    _expect("required hardware identity", envelope["status"], "fail")
    return dict(
        status="pass",
        cap=_summary(cap),
        jack=_summary(jack),
        lifted=_summary(lifted),
        plain_reference=_summary(envelope),
    )


def check(name, assembly_doc, read_fixture):
    """Check complete native inputs. All fault variants are derived from this assembly."""
    if name == "reducer":
        return _reducer(assembly_doc)
    if name == "chassis":
        return _chassis(assembly_doc)
    raise ValueError(f"Unknown joint case {name!r}")
