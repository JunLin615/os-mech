"""Reduce confirmed finite spans without interpreting a blockage as complete coverage."""

from __future__ import annotations

import math
from collections import Counter
from fractions import Fraction
from itertools import chain, pairwise

from . import engine
from ._interval_precision import public_numbers
from .intervals import REPORT_SCHEMA


def _span(first, last):
    """Keep the actual world witnesses for the selected boundaries."""
    return {
        "start_mm": first["start_mm"],
        "end_mm": last["end_mm"],
        "thickness_mm": last["end_mm"] - first["start_mm"],
        "entry_mm": first["entry_mm"],
        "exit_mm": last["exit_mm"],
    }


def _union(layers):
    result = []
    for span in sorted(chain.from_iterable(layers), key=lambda s: s["start_mm"]):
        if not result or span["start_mm"] > result[-1]["end_mm"]:
            result.append(span)
        elif span["end_mm"] > result[-1]["end_mm"]:
            result[-1] = _span(result[-1], span)
    return result


def _intersection(left, right):
    """Intersect two already disjoint, ordered lists in one traversal."""
    result = []
    i = j = 0
    while i < len(left) and j < len(right):
        a, b = left[i], right[j]
        first = a if a["start_mm"] >= b["start_mm"] else b
        last = a if a["end_mm"] <= b["end_mm"] else b
        if first["start_mm"] < last["end_mm"]:
            result.append(_span(first, last))
        if a["end_mm"] <= b["end_mm"]:
            i += 1
        if b["end_mm"] <= a["end_mm"]:
            j += 1
    return result


def _common(layers):
    shared = layers[0]
    for other in layers[1:]:
        if not shared:
            break
        shared = _intersection(shared, other)
    return shared


def _gaps(spans):
    return [b["start_mm"] - a["end_mm"] for a, b in pairwise(spans)]


def _statistics(spans):
    widths = [s["thickness_mm"] for s in spans]
    return {
        "span_count": len(spans),
        "total_mm": sum(widths)
        if widths and isinstance(widths[0], Fraction)
        else math.fsum(widths),
        "continuous_mm": max(widths, default=0.0),
        "shortest_mm": min(widths, default=0.0),
        "start_mm": spans[0]["start_mm"] if spans else None,
        "end_mm": spans[-1]["end_mm"] if spans else None,
    }


def _layer(members, confirmed, issues, *, operation=_union):
    unresolved = [name for name in members if name in issues]
    if unresolved:
        # Confirmed fragments are still visible in the sequence and raw events.
        return {
            "status": "unknown",
            "unresolved_instances": unresolved,
            "spans": None,
            "gaps_mm": None,
            **dict.fromkeys(_statistics([])),
        }
    spans = operation([confirmed[name] for name in members])
    return {"status": "ok", "spans": spans, "gaps_mm": _gaps(spans), **_statistics(spans)}


def _segment(segment, path, instances, groups, omissions):
    length = path.get("length_mm", math.dist(segment["start_mm"], segment["end_mm"]))
    confirmed = {name: [] for name in instances}
    sequence, issues = [], {}
    for i, event in enumerate(path["events"]):
        name = event["instance"]
        omitted = omissions.get((path["id"], event["segment"], name))
        if event["status"] == "unknown" or omitted:
            issue = {
                "instance": name,
                "event_index": i,
                "reason": event.get("reason", "incomplete_intervals"),
            }
            if "recheck_reason" in event:
                issue["recheck_reason"] = event["recheck_reason"]
            if omitted:
                issue["omitted"] = omitted
            issues[name] = issue
        for j, raw in enumerate(event["intervals"]):
            span = _span(raw, raw)
            # Rigid transforms can round the local length to a neighbouring
            # float. A clipped endpoint represents the same world limit.
            precise = isinstance(span["end_mm"], Fraction)
            at_end = span["end_mm"] == (
                length if precise else math.dist(event["local_start_mm"], event["local_end_mm"])
            )
            if at_end and not precise:
                span["end_mm"] = length
                span["thickness_mm"] = length - span["start_mm"]
            confirmed[name].append(span)
            sequence.append(
                {
                    "instance": name,
                    "event_index": i,
                    "span_index": j,
                    "at_start": span["start_mm"] == 0,
                    "at_end": at_end,
                    **span,
                }
            )
    sequence.sort(key=lambda s: (s["start_mm"], s["end_mm"], s["instance"]))
    members = {**{name: [name] for name in instances}, **groups}
    return {
        **segment,
        "length_mm": length,
        "status": "unknown" if issues else "ok",
        "issues": list(issues.values()),
        "sequence": sequence,
        "gaps_mm": _gaps(sequence) if not issues else None,
        "layers": {name: _layer(ids, confirmed, issues) for name, ids in members.items()},
        "union": _layer(instances, confirmed, issues),
        "common": _layer(instances, confirmed, issues, operation=_common),
    }


def _ordered(segment, expected, groups, instances):
    # Count every selected occurrence, including unexpected material. Named
    # groups replace their members with the group's disjoint union components.
    grouped = {name for layer in expected for name in groups.get(layer, ())}
    names = sorted(set(expected) | (set(instances) - grouped))
    spans = [{"layer": name, **span} for name in names for span in segment["layers"][name]["spans"]]
    spans.sort(key=lambda s: (s["start_mm"], s["end_mm"], s["layer"]))
    actual = [s["layer"] for s in spans]
    gaps = _gaps(spans)
    result = {"observed": actual, "spans": spans, "gaps_mm": gaps}
    if actual != expected:
        missing = list((Counter(expected) - Counter(actual)).elements())
        extra = list((Counter(actual) - Counter(expected)).elements())
        reason = "missing_layer" if missing else "extra_layer" if extra else "wrong_order"
        return {
            **result,
            "status": "fail",
            "value": False,
            "reason": reason,
            "missing": missing,
            "extra": extra,
        }
    if any(gap < 0 for gap in gaps):
        return {**result, "status": "fail", "value": False, "reason": "overlapping_layers"}
    return {**result, "status": "pass", "value": True}


def _quantity(metric, layers):
    if metric == "gap_mm":
        before, after = layers
        if not before or not after:
            return None, []
        return after[0]["start_mm"] - before[-1]["end_mm"], [before[-1], after[0]]
    if metric.startswith(("common_", "union_")):
        spans = _common(layers) if metric.startswith("common_") else _union(layers)
        key = "continuous_mm" if "continuous" in metric else "total_mm"
        return _statistics(spans)[key], spans
    return _statistics(layers[0])[metric], layers[0]


def _measurement_error(metric, value, spans, errors):
    """Bound the error of the selected distance before testing an inclusive limit."""
    if not errors or not spans or metric == "span_count":
        return 0

    def difference(a, b=0):
        drift_a, error_a = errors.get(a, (0, 0))
        drift_b, error_b = errors.get(b, (0, 0))
        return abs(drift_a - drift_b) + error_a + error_b

    if metric in ("start_mm", "end_mm"):
        return difference(value)
    if metric == "gap_mm":
        return difference(spans[1]["start_mm"], spans[0]["end_mm"])
    widths = [difference(s["start_mm"], s["end_mm"]) for s in spans]
    if metric == "shortest_mm" or metric.endswith("continuous_mm"):
        # Another candidate could become the extremum within its enclosure.
        return max(e - abs(s["thickness_mm"] - value) for e, s in zip(widths, spans, strict=True))
    return sum(widths)


def _sample(check, segment, groups, instances, errors):
    metric, targets = check["metric"], check["targets"]
    names = [t["id"] if isinstance(t, dict) else t for t in targets]
    unresolved = {
        member
        for name in names
        for member in segment["layers"][name].get("unresolved_instances", ())
    }
    issues = [
        issue
        for issue in segment["issues"]
        if metric == "ordered" or issue["instance"] in unresolved
    ]
    row = {"segment": segment["id"], "value": None, "margin": None}
    if issues:
        return {**row, "status": "unknown", "reason": "unresolved_pairs", "issues": issues}
    if metric == "ordered":
        return {**row, **_ordered(segment, targets, groups, instances)}
    bounded = "minimum" in check or "maximum" in check
    missing = {"status": "fail" if bounded else "unknown"}
    layers = []
    for name, target in zip(names, targets, strict=True):
        spans = segment["layers"][name]["spans"]
        if isinstance(target, dict):
            if target["span"] >= len(spans):
                return {**row, **missing, "reason": "missing_span", "target": target}
            spans = [spans[target["span"]]]
        layers.append(spans)
    value, spans = _quantity(metric, layers)
    if value is None:
        absent = [name for name, spans in zip(names, layers, strict=True) if not spans]
        return {**row, **missing, "reason": "missing_layer", "missing": absent}
    row.update(value=value, spans=spans)
    if not bounded:
        return {**row, "status": "ok"}
    margins = {}

    def limit(key):
        return Fraction(check[key]) if isinstance(value, Fraction) else check[key]

    if "minimum" in check:
        margins["minimum"] = value - limit("minimum")
    if "maximum" in check:
        margins["maximum"] = limit("maximum") - value
    bound = min(margins, key=margins.get)
    margin = margins[bound]
    error = _measurement_error(metric, value, spans, errors)
    if error and abs(margin) <= error:
        return {**row, "status": "unknown", "reason": "station_precision", "value": None}
    return {**row, "status": "pass" if margin >= 0 else "fail", "margin": margin, "limiting": bound}


def _status(rows, complete=True):
    states = {row["status"] for row in rows}
    if not complete:
        states.add("unknown")
    return next((s for s in ("fail", "unknown", "pass") if s in states), "ok")


def _check(check, segments, groups, instances, refined):
    samples = [
        _sample(check, segments[name], groups, instances, refined.get(name, {}).get("errors"))
        for name in check.get("segments", segments)
    ]
    status = _status(samples)
    complete = all(s["status"] != "unknown" for s in samples)
    result = {**check, "status": status, "complete": complete, "samples": samples}
    if check["metric"] != "ordered":
        measured = [s for s in samples if s["value"] is not None]
        result["extrema"] = {
            "complete": len(measured) == len(samples),
            "minimum": min(measured, key=lambda s: s["value"], default=None),
            "maximum": max(measured, key=lambda s: s["value"], default=None),
        }
    if status != "ok":
        # Preserve an unresolved witness instead of reporting the best known
        # pass as the limiting case. A confirmed failure takes precedence.
        result["worst"] = min(
            (s for s in samples if s["status"] == status),
            key=lambda s: (s["margin"] is None, s["margin"]),
        )
    return result


def reduce_report(probe: dict, request: dict, *, omissions: dict, refined: dict) -> dict:
    """Reduce matching evidence with the omission record and all remeasured blocked paths."""
    instances, groups = probe["instances"], request.get("groups", {})
    segments = {
        row["id"]: _segment(
            row,
            refined[row["id"]] if path["status"] == "blocked" else path,
            instances,
            groups,
            omissions,
        )
        for row, path in zip(request["segments"], probe["paths"], strict=True)
    }
    checks = [_check(c, segments, groups, instances, refined) for c in request.get("checks", [])]
    unresolved = sum(len(s["issues"]) for s in segments.values())
    complete = not unresolved and all(c["complete"] for c in checks)
    identity = {
        "schema": REPORT_SCHEMA,
        "units": "mm",
        "versions": probe["versions"],
        "assembly_id": probe["assembly_id"],
        "pose_id": probe["pose_id"],
        "input_id": probe["input_id"],
        "probe_id": probe["query_id"],
        "request_id": engine._identity(request),
    }
    return {
        **identity,
        "query_id": engine._identity(identity),
        **({"source": request["source"]} if "source" in request else {}),
        "positions": probe["positions"],
        "instances": instances,
        "groups": groups,
        "status": _status(checks, complete),
        "complete": complete,
        "coverage": {**probe["coverage"], "unresolved_pairs": unresolved},
        "segments": [public_numbers(s) if i in refined else s for i, s in segments.items()],
        "checks": public_numbers(checks) if refined else checks,
        "probe": probe,
    }
