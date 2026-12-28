"""Geometric witnesses for an installed stack, in the screw's under-head frame."""

from __future__ import annotations

import math
from itertools import pairwise, product

from os_mech import audit, check_contacts
from os_mech.intervals import analyze_intervals

from ._base import status, tube, turn

# The kernel's contact guard is 1e-6 mm. This value only distinguishes roundoff
# from an explicitly unresolved measurement. It is never added to a fit limit.
_GUARD = 1e-6


def _station(frame, point):
    return math.fsum((a - b) * d for a, b, d in zip(frame.origin, point, frame.z, strict=True))


def _spread(values):
    return max(values) - min(values) if values else None


def _cylinder(face, frame):
    """Recover the directed range from the tight face box, independent of its area.

    For a complete cylinder the radial contribution on box axis i is
    r*sqrt(1-z_i**2). Use the strongest axial component to avoid cancellation.
    A partial or interrupted cylinder must also reproduce area and centroid.
    """
    inv = frame.inverse()
    if math.hypot(*inv.direction(face["axis"])[:2]) > 1e-10:
        return None
    if math.hypot(*inv.point(face["point"])[:2]) > 1e-8:
        return None
    i = max(range(3), key=lambda k: abs(frame.z[k]))
    r = face["radius"]
    extra = r * math.hypot(frame.x[i], frame.y[i])
    lo, hi = sorted(
        (frame.origin[i] - face["bounds_mm"][k][i] - delta) / frame.z[i]
        for k, delta in (("min", extra), ("max", -extra))
    )
    if hi <= _GUARD:
        return None
    expected = frame.point((0, 0, -(lo + hi) / 2))
    error = max(
        abs(hi - lo - face["area_mm2"] / (math.tau * r)), math.dist(expected, face["centroid_mm"])
    )
    return dict(
        start_mm=lo,
        end_mm=hi,
        radius_mm=r,
        length_mm=hi - lo,
        face=face,
        consistency_error_mm=error,
    )


def cylindrical_land(inspection, frame, *, side, major):
    """Pick the first inward bore or the unique full major-diameter land."""
    rows = []
    for face in inspection["faces"]:
        if face["type"] == "cylinder" and face["side"] == side:
            row = _cylinder(face, frame)
            if row is not None:
                rows.append(row)
    if not rows:
        return {"status": "fail", "reason": "no_coaxial_cylinder"}
    rows.sort(key=lambda r: r["start_mm"])
    if side == "outer":
        matching = [r for r in rows if abs(r["radius_mm"] - major / 2) <= 1e-8]
        if not matching:
            return dict(status="fail", reason="major_diameter_mismatch", candidates=rows)
        if len(matching) > 1:
            return dict(status="unknown", reason="split_shank", candidates=matching)
        rows = matching
    first = rows[0]
    if first["consistency_error_mm"] > 1e-8:
        return dict(status="fail", reason="incomplete_cylinder", **first)
    if first["start_mm"] < -1e-8:
        return dict(status="fail", reason="starts_above_bearing", **first)
    if first["length_mm"] <= _GUARD:
        return dict(status="unknown", reason="short_land", **first)
    return dict(status="pass", reason="continuous_cylinder", **first)


class Stack:
    """Keep geometry in each part's coordinates and all evidence at one pose."""

    def __init__(self, scene, ids, local, positions):
        self.scene = scene
        self.ids = ids
        self.pose = scene.positions(positions)
        frames = scene.frames(self.pose)
        self.frame = frames[ids[0]].compose(local)
        self.parts = {key: scene.parts[scene.instances[key]["part"]] for key in ids}
        self.inspect = {key: part.inspect() for key, part in self.parts.items()}
        # Identical placements cancel exactly. Composing an oblique frame
        # and its inverse can otherwise shift the bore by a few ulps.
        self.local = {
            key: local
            if frames[key] == frames[ids[0]]
            else frames[key].inverse().compose(self.frame)
            for key in ids
        }
        self.regions = {key: [] for key in ids}
        self.low, self.high, self.extent = -1.0, 1.0, 0.0
        self.tip_bound = -math.inf
        for key in ids:
            bounds = self.inspect[key]["bounds_mm"]
            inv = self.local[key].inverse()
            for corner in product(*zip(bounds["min"], bounds["max"], strict=True)):
                x, y, z = inv.point(corner)
                self.low = min(self.low, -z - 1)
                self.high = max(self.high, -z + 1)
                if key == ids[0]:
                    self.tip_bound = max(self.tip_bound, -z)
                    self.extent = max(self.extent, math.hypot(x, y) + 1)
        scale = max(abs(self.low), abs(self.high), *map(abs, self.frame.origin))
        self.roundoff = 128 * math.ulp(scale)
        # A cardinal local axis gives a direct axial face bound. An oblique
        # projection needs an error budget for each end of a measured span.
        direct = all(sum(v != 0 for v in self.local[key].z) == 1 for key in (ids[0], ids[-1]))
        self.projection_error = 0.0 if direct else 2 * self.roundoff

    def region(self, key, label, r1, r2, start, end, kind="keep_material"):
        body = tube(r1, r2, -end, -start, frame=self.local[key])
        self.regions[key].append(dict(id=label, kind=kind, region=body))

    def envelope(self, radius, tip):
        # The nominal shaft gauge used against every obstacle must enclose
        # the actual screw below the seating plane, even on an asymmetric tip.
        key = self.ids[0]
        body = turn(
            [
                [0, -tip],
                [radius, -tip],
                [radius, 0],
                [self.extent, 0],
                [self.extent, -self.low],
                [0, -self.low],
            ],
            frame=self.local[key],
        )
        self.regions[key].append(dict(id="shaft_limit", kind="inside", region=body))

    def proofs(self):
        rows = []
        for key, regions in self.regions.items():
            if not regions:
                continue
            report = audit(
                self.parts[key],
                dict(
                    schema="os-mech/audit/1",
                    units="mm",
                    screen={"sample_walls": False},
                    regions=regions,
                ),
            )
            checks = [c for c in report["checks"] if "id" in c]
            rows.append(
                dict(
                    instance=key,
                    subject_id=report["subject_id"],
                    requirements_id=report["requirements_id"],
                    checks=checks,
                    status=status(checks) if len(checks) == len(regions) else "unknown",
                )
            )
        return dict(status=status(rows), parts=rows)

    def measure(self, radii):
        def line(label, x, y):
            return dict(
                id=label,
                start_mm=list(self.frame.point((x, y, -self.low))),
                end_mm=list(self.frame.point((x, y, -self.high))),
            )

        lines = [line("axis", 0, 0)]
        # Sample away from the usual meridian seam. Full material annuli below
        # protect the angular spaces between these four directed centerlines.
        groups = {}
        for i, r in enumerate(dict.fromkeys(radii)):
            groups[r] = []
            for j in range(4):
                theta = math.tau * (j / 4 + 1 / 32)
                groups[r].append(len(lines))
                lines.append(line(f"seat{i}_{j}", r * math.cos(theta), r * math.sin(theta)))
        query = dict(
            schema="os-mech/interval-analysis/1",
            units="mm",
            instances=self.ids,
            segments=lines,
            accelerate=False,
        )
        report = analyze_intervals(self.scene, query, positions=self.pose)
        self.samples = {
            r: [report["segments"][i] for i in indices] for r, indices in groups.items()
        }
        self.axis = report["segments"][0]
        return report

    def spans(self, line, key):
        spans = line["layers"][key]["spans"]
        if spans is None:
            return None
        return [
            (_station(self.frame, s["entry_mm"]), _station(self.frame, s["exit_mm"])) for s in spans
        ]

    def seats(self, radii, width):
        pairs = [dict(left=a, right=b, reason="required bearing") for a, b in pairwise(self.ids)]
        contacts = check_contacts(self.scene, pairs, positions=self.pose)
        rows = []
        previous = [None] * 4
        for i, (pair, radius) in enumerate(zip(contacts["pairs"], radii, strict=True)):
            a, b = pair["left"], pair["right"]
            # Retain the preceding layer span at this same azimuth. Opposing
            # high and low spots can have a perfectly nominal mean thickness.
            samples = [
                self._seat(line, a, b, prior)
                for line, prior in zip(self.samples[radius], previous, strict=True)
            ]
            previous = [(s["entry_mm"], s["back_mm"]) if "gap_mm" in s else None for s in samples]
            row = dict(
                left=a,
                right=b,
                radius_mm=radius,
                contact=pair,
                samples=samples,
                status=status([pair, *samples]),
            )
            if all("gap_mm" in x for x in samples):

                def average(k, samples=samples):
                    return math.fsum(x[k] for x in samples) / len(samples)

                position = average("exit_mm")
                start = average("entry_mm")
                end = average("back_mm")
                row.update(
                    station_mm=position,
                    minimum_gap_mm=min(s["gap_mm"] for s in samples),
                    maximum_gap_mm=max(s["gap_mm"] for s in samples),
                )
                # All points must witness one planar bearing at a common height.
                spread = max(_spread([s[k] for s in samples]) for k in ("exit_mm", "entry_mm"))
                if spread > self.roundoff:
                    row.update(
                        status="fail" if spread > _GUARD or row["status"] == "fail" else "unknown",
                        reason="uneven_bearing",
                    )
                if row["status"] == "pass":
                    depth = min(0.1, (end - start) / 4, (position - average("front_mm")) / 4)
                    if depth <= _GUARD:
                        row.update(status="unknown", reason="thin_bearing")
                    else:
                        self.region(
                            a,
                            f"bearing{i}",
                            radius - width / 2,
                            radius + width / 2,
                            position - depth,
                            position,
                        )
                        self.region(
                            b,
                            f"support{i}",
                            radius - width / 2,
                            radius + width / 2,
                            start,
                            start + depth,
                        )
            rows.append(row)
        layers = [self._layer(first, second) for first, second in pairwise(rows)]
        return rows, layers

    def _layer(self, first, second):
        # Both boundaries of an intermediate part must agree across both
        # rings, even if each ring separately lies on a plane.
        def readings(near, far):
            return [
                s[k] for row, k in ((first, near), (second, far)) for s in row["samples"] if k in s
            ]

        front = readings("entry_mm", "front_mm")
        back = readings("back_mm", "exit_mm")
        layer = dict(
            instance=first["right"],
            entry_mm=None,
            exit_mm=None,
            thickness_mm=None,
            entry_spread_mm=_spread(front),
            exit_spread_mm=_spread(back),
        )
        spread = max(layer["entry_spread_mm"] or 0, layer["exit_spread_mm"] or 0)
        complete = len(front) == len(back) == len(first["samples"]) + len(second["samples"])
        if spread > self.roundoff or not complete:
            verdict = "fail" if spread > _GUARD else "unknown"
            reason = "uneven_layer" if spread > self.roundoff else "unresolved_layer"
            if first["status"] == "pass" or (verdict == "fail" and first["status"] == "unknown"):
                first.update(status=verdict, reason=reason)
            return dict(**layer, status=verdict, reason=reason)
        entry = math.fsum(front) / len(front)
        exit_ = math.fsum(back) / len(back)
        return {
            **layer,
            "status": "pass",
            "entry_mm": entry,
            "exit_mm": exit_,
            "thickness_mm": exit_ - entry,
        }

    def _seat(self, line, a, b, previous):
        left, right = self.spans(line, a), self.spans(line, b)
        base = {"segment": line["id"]}
        if left is None or right is None or self.roundoff > _GUARD:
            return dict(**base, status="unknown", reason="unresolved_bearing")
        if not left or not right:
            return dict(
                **base,
                status="fail",
                reason="missing_layer",
                absent=[key for key, spans in ((a, left), (b, right)) if not spans],
            )
        if a == self.ids[0]:
            front, exit_ = min(left, key=lambda span: abs(span[1]))
            drift = abs(exit_)
        elif previous is not None:
            front, exit_ = min(left, key=lambda span: abs(span[0] - previous[0]))
            drift = max(abs(front - previous[0]), abs(exit_ - previous[1]))
        else:
            return dict(**base, status="unknown", reason="unresolved_previous_layer")
        entry, back = min(right, key=lambda span: abs(span[0] - exit_))
        gap = entry - exit_
        base.update(front_mm=front, exit_mm=exit_, entry_mm=entry, back_mm=back, gap_mm=gap)
        if drift > self.roundoff:
            return dict(
                **base, status="fail" if drift > _GUARD else "unknown", reason="wrong_station"
            )
        if abs(gap) > self.roundoff:
            return dict(
                **base,
                status="fail" if abs(gap) > _GUARD else "unknown",
                reason="unseated" if gap > 0 else "wrong_order_or_overlap",
            )
        return dict(**base, status="pass", reason="bearing")
