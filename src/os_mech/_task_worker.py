"""Run one declarative task in a disposable interpreter. No persistent state."""

import json
import os
import sys

from . import engine, model
from .errors import KernelError
from .tasks import run_task


def main():
    # Native libraries may use fd 1 directly, bypassing Python's stdout.
    with os.fdopen(os.dup(sys.stdout.fileno()), "wb") as pipe:
        os.dup2(sys.stderr.fileno(), sys.stdout.fileno())
        request = model.loads(sys.stdin.buffer.readline().decode("ascii"))
        packet = {"request_id": engine._identity(request)}
        try:
            packet["result"] = run_task(request)
        except model.ModelError as exc:
            packet["error"] = {"path": exc.path, "message": str(exc), "code": exc.code}
        except KernelError as exc:
            packet["error"] = {"feature": exc.feature, "message": str(exc), "code": exc.code}
        pipe.write(
            json.dumps(packet, allow_nan=False, separators=(",", ":")).encode("ascii") + b"\n"
        )


if __name__ == "__main__":
    main()
