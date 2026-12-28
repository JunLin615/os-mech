"""One isolated file transfer. Keep native parser diagnostics out of the protocol."""

import json
import os
import sys

from .errors import KernelError
from .model import ModelError


def _read(data: bytes, options: dict) -> dict:
    from ._exchange import read

    diagnostics = []
    try:
        return read(data, diagnostics, **options)
    except ModelError as exc:
        error = {"code": exc.code, "message": str(exc), "path": exc.path}
    except KernelError as exc:
        error = {"code": exc.code, "message": str(exc)}
    return {"error": error, "diagnostics": diagnostics}


def main() -> None:
    # OCCT can print directly to the native stdout descriptor even with its
    # messenger disabled. Only the private child redirects this descriptor.
    with os.fdopen(os.dup(sys.stdout.fileno()), "wb") as channel:
        os.dup2(sys.stderr.fileno(), sys.stdout.fileno())
        options = json.loads(sys.stdin.buffer.readline())
        reply = _read(sys.stdin.buffer.read(), options)
        channel.write(json.dumps(reply, allow_nan=False, separators=(",", ":")).encode("ascii"))


if __name__ == "__main__":
    main()
