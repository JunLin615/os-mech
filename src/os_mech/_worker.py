"""Private JSON-lines entry point. The parent owns this process and its lifetime."""

import json
import sys

from . import model
from .errors import KernelError


def _evaluate(cache, request: dict) -> dict:
    model._fields(request, "", ("id", "design", "overrides", "requirements"))
    try:
        report, stats = cache.evaluate(
            request["design"],
            overrides=request["overrides"],
            requirements=request["requirements"],
        )
        return {"report": report, "stats": stats}
    except model.ModelError as exc:
        error = {"code": exc.code, "path": exc.path, "message": str(exc)}
    except KernelError as exc:
        error = {"code": exc.code, "feature": exc.feature, "message": str(exc)}
    return {"error": error}


def main() -> None:
    from .cache import FeatureCache

    cache = FeatureCache(max_features=int(sys.argv[1])) if len(sys.argv) > 1 else FeatureCache()
    for line in sys.stdin.buffer:
        if not line.endswith(b"\n"):
            raise model.ModelError("invalid_json", "$", "Incomplete worker request")
        request = model._object(model.loads(line.decode("utf-8")), "")
        if type(request.get("id")) is not int:
            raise model.ModelError("invalid_id", "id", "Expected an integer request ID")
        reply = {"id": request["id"], **_evaluate(cache, request)}
        text = json.dumps(reply, allow_nan=False, ensure_ascii=True, separators=(",", ":"))
        sys.stdout.buffer.write(text.encode("ascii") + b"\n")
        sys.stdout.buffer.flush()


if __name__ == "__main__":
    main()
