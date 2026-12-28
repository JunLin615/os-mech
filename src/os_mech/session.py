"""Transactional geometry reuse across parts, assemblies, projects and poses."""

from collections import Counter
from threading import Lock

from . import engine, model
from .assembly import Assembly
from .cache import FeatureCache
from .errors import KernelError
from .project import ASSEMBLY, _evaluate_source
from .revisions import _rejection


class _SessionAssembly(Assembly):
    def __init__(self, document, build):
        self._initialize(document, build)


class DesignSession:
    """An in-process, bounded geometry cache. Always rebuild poses and remeasure checks."""

    def __init__(self, max_features=1024):
        self._cache = FeatureCache(max_features=max_features)
        self._lock = Lock()

    def clear(self):
        with self._lock:
            self._cache.clear()

    def evaluate(self, document, requirements=None, *, overrides=None, positions=None):
        """Return (normal report, cache evidence), committing one entire successful model."""
        with self._lock:
            cache = self._cache
            staged = cache._entries.copy()
            evidence = {}

            def part(name, raw):
                if cache._limit:
                    body, stats = cache._stage(model.resolve(raw), staged)
                else:
                    body = engine.build(raw)
                    stats = {"reused": [], "built": [x["id"] for x in body._design["features"]]}
                evidence[name] = stats
                return body

            def builder(source):
                if source["schema"] == ASSEMBLY:
                    return _SessionAssembly(source, part)
                return part("part", source)

            obj, report = _evaluate_source(
                document, requirements, overrides=overrides, positions=positions, builder=builder
            )
            commit = _rejection(report) is None
            if isinstance(obj, Assembly):
                bodies = obj._parts.values()
                count = len(obj._nodes)
            else:
                bodies = [obj]
                count = 1
            # Assembly reports omit local datum status. A published feature may
            # belong to multiple definitions, so withhold the entire transaction.
            if commit:
                for body in bodies:
                    if body._design.get("datums") and _rejection(body.report()) is not None:
                        commit = False
                        break
            if commit and cache._limit:
                cache._entries = staged
            return report, {
                "published": bool(commit and cache._limit),
                "entries": len(cache._entries),
                "parts": evidence,
                "occurrences": count,
                **{
                    k: sum(len(stats[k]) for stats in evidence.values())
                    for k in ("reused", "built")
                },
            }


def evaluate_series(document, candidates, requirements=None, *, max_features=1024):
    """Screen independent parameter and pose candidates against one frozen policy."""
    document = model.normalize_numbers(document)
    requirements = model.normalize_numbers(requirements, "requirements")
    controls = []
    seen = set()
    for i, sample in enumerate(model._array(candidates, "candidates")):
        path = f"candidates[{i}]"
        item = model._object(sample, path)
        model._fields(item, path, ("id",), ("overrides", "positions"))
        name = model._new_id(item, path, seen)
        seen.add(name)
        controls.append(
            (
                name,
                {
                    key: model._object(item[key], path + "." + key)
                    for key in ("overrides", "positions")
                    if key in item
                },
            )
        )
    cache = DesignSession(max_features)
    rows = []
    for name, parameters in controls:
        result = {"id": name}
        try:
            report, ev = cache.evaluate(document, requirements, **parameters)
            result.update(status=report["status"], report=report, cache=ev)
        except model.ModelError as exc:
            result.update(
                status="error", error={"code": exc.code, "path": exc.path, "message": str(exc)}
            )
        except KernelError as exc:
            result.update(
                status="unknown",
                error={"code": exc.code, "feature": exc.feature, "message": str(exc)},
            )
        rows.append(result)
    counts = Counter(row["status"] for row in rows)
    return {
        "schema": "os-mech/series-report/1",
        "units": "mm",
        "status": next(s for s in ("error", "fail", "unknown", "pass", "not_run") if counts[s]),
        "counts": dict(counts),
        "source_id": engine._identity(document),
        "policy_id": engine._identity(requirements) if requirements is not None else None,
        "results": rows,
    }
