"""Geometric witnesses for an installed stack, in the screw's under-head frame."""

from __future__ import annotations

import math
from dataclasses import dataclass
from fractions import Fraction
from itertools import pairwise, product

from os_mech import Frame, audit, check_contacts
from os_mech.intervals import analyze_intervals

from ._base import status, tube, turn

# The kernel's contact guard is 1e-6 mm. This value only distinguishes roundoff
# from an explicitly unresolved measurement. It is never added to a fit limit.
_GUARD = 1e-6


def _mm(value):
    """Keep the round-trip decimal coordinate before any station arithmetic."""
    return Fraction(str(value))


def _cardinal(direction):
    if direction.count(0) == 2:
        return next((i for i, v in enumerate(direction) if abs(v) == 1), None)
    return None


@dataclass(frozen=True)
class _Axis:
    """One signed coordinate of the head plane in a part's local frame."""

    index: int
    sign: int
    origin: Fraction

    def station(self, point):
        return self.sign * (self.origin - _mm(point[self.index]))


def _placements(instances, pose, key):
    """Keep translations separate until any common parent or rigid pose cancels."""
    steps = []
    while key is not None:
        node = instances[key]
        frame = Frame.from_dict(node["frame"])
        if frame != Frame.identity():
            steps.append(frame)
        if pose.get(key):
            steps.append((node["joint"], pose[key]))
        key = node.get("parent")
    return steps


def _placed_point(steps, point):
    """Locate a probe reference using the stored binary64 placement operands.

    Keep every term until the installed origins have been subtracted. A
    rounded world frame can hide a displacement present on the measured ray.
    """

    def shift(point, offset, factor=1):
        return tuple(p + factor * Fraction(v) for p, v in zip(point, offset, strict=True))

    def rotate(frame, point):
        return tuple(
            sum(Fraction(c) * p for c, p in zip(row, point, strict=True))
            for row in zip(frame.x, frame.y, frame.z, strict=True)
        )

    point = tuple(map(Fraction, point))
    for step in steps:
        if isinstance(step, Frame):
            point = shift(rotate(step, point), step.origin)
        else:
            joint, value = step
            if joint["type"] == "prismatic":
                point = shift(point, joint["axis"], Fraction(value))
            else:
                turn = Frame.axis_angle(joint["axis"], value)
                pivot = joint["pivot"]
                point = shift(rotate(turn, shift(point, pivot, -1)), pivot)
    return point


def _placement_error(instances, frames, pose, key, local, scale):
    """Reserve roundoff for the entire path from a measured part to the root.

    A small final origin can hide large, cancelling translations. Carry a
    bound on the distance to the measured stations through each parent and
    account for the joint before the resulting origin is rounded.
    """
    reach = scale + math.hypot(*local.origin)
    errors = []
    while key is not None:
        node = instances[key]
        reach += math.hypot(*node["frame"]["origin"])
        if key in pose:
            joint = node["joint"]
            if joint["type"] == "prismatic":
                reach += abs(pose[key])
            else:
                pivot = math.hypot(*joint["pivot"])
                # The turn acts on the point relative to the pivot. Bound
                # angular error by arc length, capped at the diameter.
                radius = reach + pivot
                errors.append(radius * min(2.0, math.radians(math.ulp(pose[key]))))
                reach = radius + pivot
        errors.append(128 * math.ulp(max(reach, math.hypot(*frames[key].origin))))
        key = node.get("parent")
    return math.fsum(errors)


def _direct_axis(instances, pose, screw, key, local):
    """Certify an exact axial map without multiplying a rotation by its inverse.

    A numerically cardinal *result* can hide rounded projections of two
    oblique origins. Require each uncancelled step to preserve one coordinate.
    """
    i = _cardinal(local.z)
    if i is None or local.x[i] or local.y[i]:
        return None
    origin, sign = _mm(local.origin[i]), int(local.z[i])
    source = _placements(instances, pose, screw)
    target = _placements(instances, pose, key)
    while source and target and source[-1] == target[-1]:
        source.pop()
        target.pop()
    for inverse, steps in ((False, source), (True, reversed(target))):
        for step in steps:
            if not isinstance(step, Frame):
                joint, value = step
                axis = _cardinal(joint["axis"])
                if joint["type"] == "revolute" and axis == i:
                    continue  # A spin about this axis preserves the axial coordinate.
                if joint["type"] != "prismatic" or axis is None:
                    return None
                origin += (-1 if inverse else 1) * int(joint["axis"][i]) * _mm(value)
                continue
            columns = step.x, step.y, step.z
            rows = tuple(zip(*columns, strict=True))
            if inverse:
                columns, rows = rows, columns
            j = _cardinal(columns[i])
            if j is None or _cardinal(rows[j]) != i:
                return None
            direction = int(columns[i][j])
            if inverse:
                origin = direction * (origin - _mm(step.origin[i]))
            else:
                origin = direction * origin + _mm(step.origin[j])
            i, sign = j, direction * sign
    return _Axis(i, sign, origin)


def _spread(values):
    return max(values) - min(values) if values else None


def _cylinder(face, frame, axis):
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
    r = face["radius"]
    if axis is not None:
        lo, hi = sorted(axis.station(point) for point in face["bounds_mm"].values())
    else:
        i = max(range(3), key=lambda k: abs(frame.z[k]))
        extra = r * math.hypot(frame.x[i], frame.y[i])
        lo, hi = sorted(
            (_mm(frame.origin[i]) - _mm(face["bounds_mm"][k][i]) - _mm(delta)) / _mm(frame.z[i])
            for k, delta in (("min", extra), ("max", -extra))
        )
    if hi <= _GUARD:
        return None
    expected = frame.point((0, 0, float(-(lo + hi) / 2)))
    error = max(
        abs(hi - lo - face["area_mm2"] / (math.tau * r)), math.dist(expected, face["centroid_mm"])
    )
    return dict(
        start_mm=lo,
        end_mm=hi,
        radius_mm=r,
        length_mm=float(hi - lo),
        face=face,
        consistency_error_mm=error,
    )


def cylindrical_land(stack, key, *, side, major):
    """Pick the first inward bore or the unique full major-diameter land."""
    rows = []
    axis = stack.axes[key]
    for face in stack.inspect[key]["faces"]:
        if face["type"] == "cylinder" and face["side"] == side:
            row = _cylinder(face, stack.local[key], axis)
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
    if axis is not None and _cardinal(first["face"]["axis"]) != axis.index:
        return dict(status="unknown", reason="unresolved_axis", **first)
    return dict(status="pass", reason="continuous_cylinder", **first)


def public_land(land):
    """Round private station values only when emitting geometric evidence."""
    row = {k: float(v) if isinstance(v, Fraction) else v for k, v in land.items()}
    if "candidates" in row:
        row["candidates"] = [public_land(candidate) for candidate in row["candidates"]]
    return row


class Stack:
    """Keep geometry in each part's coordinates and all evidence at one pose."""

    def __init__(self, scene, ids, local, positions):
        self.scene = scene
        self.ids = ids
        self.pose = scene.positions(positions)
        frames = scene.frames(self.pose)
        self.frame = frames[ids[0]].compose(local)
        instances = scene.instances
        self.parts = {key: scene.parts[instances[key]["part"]] for key in ids}
        self.axes = {
            key: _direct_axis(instances, self.pose, ids[0], key, local) for key in (ids[0], ids[-1])
        }
        self.inspect = {key: part.inspect() for key, part in self.parts.items()}
        # Match the probe's installation, including displacements lost in
        # rounded world frames. Only identical placement paths cancel here.
        source = _placements(instances, self.pose, ids[0])
        self.head = _placed_point(source, local.origin)
        self.local = {}
        for key in ids:
            steps = _placements(instances, self.pose, key)
            if steps == source:
                self.local[key] = local
                continue
            origin = _placed_point(steps, (0, 0, 0))
            delta = tuple(float(a - b) for a, b in zip(self.head, origin, strict=True))
            inv = frames[key].inverse()
            self.local[key] = Frame(
                inv.direction(delta), inv.direction(self.frame.x), inv.direction(self.frame.z)
            )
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
        # Distances along the ray and the head-relative start are local.
        # A distant world origin can make the ray unusable, but must never
        # increase the discrepancy accepted between measured stations.
        span_scale = max(abs(self.low), abs(self.high))
        self.roundoff = 128 * math.ulp(span_scale)
        scale = max(span_scale, *map(abs, self.frame.origin))
        self.world_roundoff = 128 * math.ulp(scale)
        tip_axis = self.axes[ids[0]]
        if tip_axis is not None:
            box = self.inspect[ids[0]]["bounds_mm"]
            self.tip_bound = max(tip_axis.station(point) for point in box.values())
        else:
            self.tip_bound = _mm(self.tip_bound)
        # Only the screw and receiver placement paths contribute to the
        # projection. Keep this uncertainty separate from seat tolerances.
        self.probe_error = sum(
            _placement_error(instances, frames, self.pose, key, self.local[key], scale)
            for key in self.axes
        )
        self.projection_error = 0.0 if all(self.axes.values()) else self.probe_error

    def matches_end(self, key, sample, station):
        """Confirm the centerline against the same bound seen by the kernel.

        With a distant local origin the binary64 coordinates of the native
        end face can differ measurably from their round-trip decimal values.
        Reproduce that specific displacement only for the witness check.
        """
        axis = self.axes[key]
        if axis is None:
            return abs(sample - station) <= self.roundoff
        bound = float(axis.origin - axis.sign * station)
        native = axis.sign * (self.local[key].origin[axis.index] - bound)
        return abs(sample - native) <= self.roundoff and abs(sample - station) <= _GUARD

    def region(self, key, label, r1, r2, start, end, kind="keep_material"):
        body = tube(r1, r2, float(-end), float(-start), frame=self.local[key])
        self.regions[key].append(dict(id=label, kind=kind, region=body))

    def envelope(self, radius, tip):
        # The nominal shaft gauge used against every obstacle must enclose
        # the actual screw below the seating plane, even on an asymmetric tip.
        key = self.ids[0]
        body = turn(
            [
                [0, float(-tip)],
                [radius, float(-tip)],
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

    def _axial_rate(self, line):
        distance = math.fsum(
            (a - b) * z
            for a, b, z in zip(line["start_mm"], line["end_mm"], self.frame.z, strict=True)
        )
        return distance / line["length_mm"]

    def spans(self, line, key):
        spans = line["layers"][key]["spans"]
        if spans is None:
            return None
        # Use distances along this ray. Rounded world crossings can lose a
        # small gap or shift every bearing together relative to the head.
        start = math.fsum(
            float(h - Fraction(p)) * z
            for h, p, z in zip(self.head, line["start_mm"], self.frame.z, strict=True)
        )
        rate = self._axial_rate(line)
        return [(start + rate * s["start_mm"], start + rate * s["end_mm"]) for s in spans]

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
        if left is None or right is None or self.world_roundoff > _GUARD:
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
        # For adjacent spans the interval report already subtracted the
        # crossings before rounding them. Keep the signed gap it measured.
        if line["gaps_mm"]:
            before, after = left.index((front, exit_)), right.index((entry, back))
            for i, (p, q) in enumerate(pairwise(line["sequence"])):
                if (p["instance"], p["span_index"]) == (a, before) and (
                    q["instance"],
                    q["span_index"],
                ) == (b, after):
                    gap = self._axial_rate(line) * line["gaps_mm"][i]
                    break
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
