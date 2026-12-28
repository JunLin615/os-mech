# Numeric inputs in Python

Pass finite Python integers and floats, or NumPy integer and floating scalars.
OS Mech does not import NumPy. The optional input support uses the NumPy types
already loaded by your application. JSON files keep their original syntax.

## Coordinates

Use a list or tuple of scalars. Convert an array explicitly with `.tolist()`.

```python
import numpy as np
from os_mech import Frame, array_frames

axis = tuple(-np.array([1., 0., 0.]))
pose = Frame(x=axis)
point = np.array([1., 2., 3.])
assert pose.point(point.tolist()) == (-1., -2., 3.)
assert len(array_frames(np.int32(3), step=(np.float32(0.5), 0, 0))) == 3
```

Coordinates and dimensions must fit a finite binary64 value exactly. Pass a
deliberately rounded Python float if your application accepts a loss of
precision. An extended-precision `longdouble` is accepted only when conversion
preserves its value. A float32 retains its actual stored value, so a decimal
such as `0.1` can differ from its Python float spelling.

Integer counts and seeds keep integer precision. A floating-point count such
as `3.0` is invalid. Boolean flags require a Python bool. Numeric fields reject
booleans, complex values, dates, time intervals, arrays and other number-like
objects. When a field fails validation, inspect `ModelError.code` and
`ModelError.path`.

## Replay and identities

For a JSON-compatible copy of a Python request, call
`os_mech.model.normalize_numbers(request)`. It preserves integer and floating
tokens separately, converts tuples to lists, and validates finite numbers and
string keys. The target operation still checks its own schema and units.
Task calls and isolated workers perform this step automatically.

Source identities distinguish `3` from `3.0`. A NumPy integer matches the first
token and a NumPy float with the same value matches the second. Both values
resolve to the same geometric dimension and can reuse a [cached feature](cache.md).
See [the protocol](protocol.md) for checks and error handling.

Conversion preserves the input value, including any rounding that happened
before the call. A model rounded to `float32` may describe a slightly different
socket or support plane. Use the original dimensions when testing a tight
clearance or intended coincidence.
