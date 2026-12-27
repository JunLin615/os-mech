"""Public errors independent of the geometry backend."""


class KernelError(RuntimeError):
    """A geometry failure with a machine-readable code and optional feature ID."""

    def __init__(self, code: str, message: str, feature: str | None = None):
        super().__init__(message)
        self.code = code
        self.feature = feature
