"""Transactional reuse of validated single-part feature results within one process."""

from collections import OrderedDict
from threading import Lock

from . import engine, interfaces, model
from .revisions import _rejection
from .solids import dependencies


def _namespace(design: dict) -> str:
    from . import _cache

    return engine._identity(
        {
            "schema": design["schema"],
            "units": design["units"],
            "versions": engine._versions(),
            "precision": _cache.precision(),
            "bind_mm": interfaces.BIND_MM,
            "bind_deg": interfaces.BIND_DEG,
        }
    )


class FeatureCache:
    """A bounded, single-writer LRU of geometric features with atomic publication."""

    def __init__(self, max_features: int = 256):
        max_features = model._scalar(max_features, "max_features")
        if type(max_features) is not int or max_features < 0:
            raise model.ModelError(
                "invalid_number", "max_features", "Expected a nonnegative integer"
            )
        self._limit = max_features
        self._entries = OrderedDict()
        self._lock = Lock()

    def clear(self) -> None:
        """Drop all retained feature geometry."""
        with self._lock:
            self._entries.clear()

    def evaluate(
        self,
        design: dict,
        *,
        overrides: dict | None = None,
        requirements: dict | None = None,
    ) -> tuple[dict, dict]:
        """Return a fresh part report and ordered lists of reused and built feature IDs."""
        with self._lock:
            if not self._limit:
                part = engine.build(design, overrides=overrides)
                names = [f["id"] for f in part._design["features"]]
                return part.report(requirements), {"reused": [], "built": names, "entries": 0}
            return self._evaluate(model.resolve(design, overrides), requirements)

    def _evaluate(self, design: dict, requirements: dict | None) -> tuple[dict, dict]:
        staged = self._entries.copy()
        part, stats = self._stage(design, staged)
        report = part.report(requirements)
        if _rejection(report) is None:
            self._entries = staged
        return report, {**stats, "entries": len(self._entries)}

    def _stage(self, design: dict, staged: OrderedDict):
        """Build a detached result while keeping all changes local to the transaction."""
        from . import _cache, _kernel

        # Read only the last committed snapshot, even if an early miss would
        # evict a later hit. New entries and recency changes are tentative.
        namespace = _namespace(design)
        keys, shapes = {}, {}
        reused, built = [], []
        for feature in design["features"]:
            name = feature["id"]
            refs = dependencies(feature)
            key = engine._identity(
                {
                    "namespace": namespace,
                    "feature": feature,
                    "dependencies": {role: keys[ref] for role, ref in refs.items()},
                }
            )
            if key in self._entries or key in staged:
                shape = self._entries[key] if key in self._entries else staged[key]
                reused.append(name)
            else:
                # Repeated references to a single operand share one local copy.
                operands = {
                    ref: _cache.copy_shape(shapes[ref], ref) for ref in dict.fromkeys(refs.values())
                }
                shape = _kernel._evaluate(feature, operands)
                built.append(name)
            keys[name], shapes[name] = key, shape
            staged[key] = shape
            staged.move_to_end(key)
            if len(staged) > self._limit:
                staged.popitem(last=False)

        result = design["result"]
        shape = _cache.copy_shape(shapes[result], result)
        part = engine.Part(shape, design, _kernel.volume(shape))
        return part, {"reused": reused, "built": built}
