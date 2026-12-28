"""A serial, restartable evaluator for trusted local design documents."""

from __future__ import annotations

import json
import subprocess
import sys
import threading
import time
import weakref
from contextlib import suppress

from . import engine, model
from .errors import KernelError


class WorkerError(RuntimeError):
    """A transport or process failure that prevents a verification decision."""

    def __init__(self, code: str, message: str):
        super().__init__(message)
        self.code = code


def _check_json(value, path: str) -> None:
    # json.dumps alone coerces non-string object keys and accepts subclasses.
    if type(value) is dict:
        for key, child in model._object(value, path).items():
            _check_json(child, model._child(path, key))
    elif type(value) in (list, tuple):
        for index, child in enumerate(value):
            _check_json(child, f"{path}[{index}]")
    elif type(value) in (float, int):
        model._literal(value, path)
    elif type(value) is str:
        try:
            value.encode("utf-8")
        except UnicodeEncodeError as exc:
            raise model.ModelError("invalid_text", path, "Expected Unicode scalar values") from exc
    elif value is not None and type(value) not in (bool, str):
        raise model.ModelError("invalid_type", path, "Expected a JSON value")


def _encode(request: dict) -> bytes:
    try:
        for key in ("design", "overrides", "requirements"):
            if request[key] is not None or key == "design":
                path = "overrides" if key == "overrides" else ""
                _check_json(model._object(request[key], path), path)
        text = json.dumps(request, allow_nan=False, ensure_ascii=True, separators=(",", ":"))
        return text.encode("ascii") + b"\n"
    except model.ModelError:
        raise
    except (ValueError, RecursionError) as exc:
        raise model.ModelError("invalid_json", "$", "Could not serialize candidate") from exc


def _matches_input(report: dict, stats: dict, request: dict) -> bool:
    """Recompute input identities without loading the native backend in the parent."""
    from ._evidence import consistent

    try:
        resolved = model.resolve(request["design"], request["overrides"])
        criteria = request["requirements"]
        if criteria is not None:
            criteria = model.resolve_requirements(criteria)
        expected = engine._identity(criteria) if criteria is not None else None
        if not consistent(report, resolved, criteria):
            return False
    except (KeyError, TypeError, ValueError, ArithmeticError, IndexError, KernelError):
        return False
    names = [f["id"] for f in resolved["features"]]
    reused = set(stats["reused"])
    return (
        report["versions"] == engine._versions()
        and report["design_id"] == engine._identity(resolved)
        and report["requirements_id"] == expected
        and report["parameters"] == resolved["parameters"]
        and stats["reused"] == [name for name in names if name in reused]
        and stats["built"] == [name for name in names if name not in reused]
    )


def _valid_result(report, stats, request: dict, limit: int) -> bool:
    if type(report) is not dict or type(stats) is not dict:
        return False
    checks = report.get("checks")
    if type(checks) is not list or any(
        type(check) is not dict
        or type(check.get("id")) is not str
        or check.get("status") not in ("pass", "fail", "unknown")
        for check in checks
    ):
        return False
    criteria = request["requirements"]
    if criteria is not None:
        requested = criteria.get("checks")
        if type(requested) not in (list, tuple) or len(requested) != len(checks):
            return False
        if any(
            type(source) is not dict or source.get("id") != check["id"]
            for source, check in zip(requested, checks, strict=True)
        ):
            return False
    statuses = {check["status"] for check in checks}
    expected = next((s for s in ("fail", "unknown", "pass") if s in statuses), "not_run")
    return (
        report.get("schema") == "os-mech/report/1"
        and report.get("status") == expected
        and bool(checks) == (criteria is not None)
        and type(report.get("design_id")) is str
        and "requirements_id" in report
        and (
            type(report["requirements_id"]) is str if checks else report["requirements_id"] is None
        )
        and type(report.get("versions")) is dict
        and type(report.get("result")) is str
        and report["result"] == request["design"].get("result")
        and type(report.get("parameters")) is dict
        and type(report.get("volume_mm3")) in (int, float)
        and report["volume_mm3"] > 0
        and set(stats) == {"built", "reused", "entries"}
        and type(stats["entries"]) is int
        and 0 <= stats["entries"] <= limit
        and all(
            type(stats[key]) is list and all(type(name) is str for name in stats[key])
            for key in ("built", "reused")
        )
        and (limit > 0 or not stats["reused"])
        and _matches_input(report, stats, request)
    )


def _decode(line: bytes, request: dict, limit: int) -> tuple[dict, dict]:
    try:
        reply = model.loads(line.decode("utf-8"))
        _check_json(reply, "")
    except (UnicodeError, model.ModelError, RecursionError) as exc:
        raise WorkerError("worker_protocol", "Expected one strict JSON response") from exc
    if type(reply) is not dict or type(reply.get("id")) is not int or reply["id"] != request["id"]:
        raise WorkerError("worker_protocol", "Response does not match this candidate")
    if set(reply) == {"id", "report", "stats"}:
        if _valid_result(reply["report"], reply["stats"], request, limit):
            return reply["report"], reply["stats"]
    elif set(reply) == {"id", "error"} and type(reply["error"]) is dict:
        error = reply["error"]
        code, message = error.get("code"), error.get("message")
        if type(code) is str and type(message) is str:
            if set(error) == {"code", "message", "path"} and type(error["path"]) is str:
                raise model.ModelError(code, error["path"], message)
            if set(error) == {"code", "message", "feature"} and (
                error["feature"] is None or type(error["feature"]) is str
            ):
                raise KernelError(code, message, error["feature"])
    raise WorkerError("worker_protocol", "Malformed worker result")


def _spawn(limit: int) -> subprocess.Popen:
    return subprocess.Popen(
        [sys.executable, "-m", "os_mech._worker", str(limit)],
        stdin=subprocess.PIPE,
        stdout=subprocess.PIPE,
        stderr=subprocess.DEVNULL,
        creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0),
    )


def _stop(process: subprocess.Popen) -> None:
    # Terminate before closing buffered pipes. A stalled child can have a full
    # input or output pipe, so flushing a live pipe during cleanup can block.
    if process.poll() is None:
        process.kill()
    process.wait()
    for pipe in (process.stdin, process.stdout):
        with suppress(OSError):
            pipe.close()


def _exchange(process: subprocess.Popen, payload: bytes, deadline: float, limit: int) -> bytes:
    expired = threading.Event()

    def interrupt():
        expired.set()
        process.kill()

    # A watchdog interrupts both a blocked write and a partial line read, also
    # on Windows where select() cannot monitor anonymous subprocess pipes.
    watchdog = threading.Timer(max(0.0, deadline - time.monotonic()), interrupt)
    watchdog.start()
    try:
        process.stdin.write(payload)
        process.stdin.flush()
        line = process.stdout.readline(limit + 1)
    except (OSError, ValueError):
        line = b""
    finally:
        watchdog.cancel()
        watchdog.join()
    if expired.is_set() or time.monotonic() > deadline:
        raise WorkerError("worker_timeout", "Worker exceeded its candidate deadline")
    if not line:
        raise WorkerError("worker_crash", "Worker closed its pipe before replying")
    if not line.endswith(b"\n"):
        if len(line) > limit:
            raise WorkerError("worker_output_limit", "Worker response exceeds the byte limit")
        raise WorkerError("worker_protocol", "Incomplete worker response")
    return line


class IsolatedWorker:
    """Evaluate candidates using one private cache, restarting after process failures."""

    def __init__(
        self,
        *,
        timeout_s: float = 30.0,
        max_features: int = 256,
        max_output_bytes: int = 8388608,
    ):
        self._timeout = model._literal(timeout_s, "timeout_s")
        if not 0 < self._timeout <= threading.TIMEOUT_MAX:
            raise model.ModelError("invalid_number", "timeout_s", "Expected a positive timeout")
        if type(max_features) is not int or not 0 <= max_features <= sys.maxsize:
            raise model.ModelError("invalid_number", "max_features", "Expected a nonnegative count")
        if type(max_output_bytes) is not int or not 0 < max_output_bytes < sys.maxsize:
            raise model.ModelError(
                "invalid_number", "max_output_bytes", "Expected a positive count"
            )
        self._features = max_features
        self._output = max_output_bytes
        self._lock = threading.Lock()
        self._number = 0
        self._process = None
        self._closed = False

    def __enter__(self) -> IsolatedWorker:
        self._ensure_open()
        return self

    def __exit__(self, exc_type, exc_value, traceback) -> None:
        self.close()

    def _ensure_open(self) -> None:
        if self._closed:
            raise WorkerError("worker_closed", "Worker has been closed")

    def _discard(self) -> None:
        if self._process is not None:
            self._cleanup()
            self._process = None

    def close(self) -> None:
        """Reap the current process and permanently close this evaluator."""
        with self._lock:
            self._closed = True
            try:
                if self._process is not None:
                    # No request is active. Give an idle worker a chance to exit on EOF.
                    with suppress(OSError, subprocess.TimeoutExpired):
                        self._process.stdin.close()
                        self._process.wait(timeout=0.25)
            finally:
                self._discard()

    def evaluate(
        self,
        design: dict,
        *,
        overrides: dict | None = None,
        requirements: dict | None = None,
    ) -> tuple[dict, dict]:
        """Return a report and cache statistics, or raise the original domain error."""
        with self._lock:
            self._ensure_open()
            self._number += 1
            request = {
                "id": self._number,
                "design": design,
                "overrides": overrides,
                "requirements": requirements,
            }
            payload = _encode(request)
            deadline = time.monotonic() + self._timeout
            if self._process is not None and self._process.poll() is not None:
                self._discard()
            if self._process is None:
                try:
                    self._process = _spawn(self._features)
                except OSError as exc:
                    raise WorkerError("worker_start", "Could not start the worker") from exc
                self._cleanup = weakref.finalize(self, _stop, self._process)
            try:
                line = _exchange(self._process, payload, deadline, self._output)
                return _decode(line, request, self._features)
            except (model.ModelError, KernelError):
                raise
            except BaseException:
                self._discard()
                raise
