from pathlib import Path

import pytest


@pytest.fixture
def examples():
    return Path(__file__).resolve().parents[1] / "examples"


@pytest.fixture
def box():
    def make(size=(48, 34, 12), origin=(-24, -17, -12)):
        return {
            "schema": "os-mech/design/1",
            "units": "mm",
            "result": "stock",
            "features": [{"id": "stock", "op": "box", "origin": list(origin), "size": list(size)}],
        }

    return make
