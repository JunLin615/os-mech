# Parameter expressions

A design, [sketch](sketch.md) or [linkage](linkage.md) can declare independent
numbers and formulas in `parameters`. Here the shaft diameter drives the housing
bore and bolt pattern while the fit allowance stays independent.

```json
{
  "shaft.diameter": 10,
  "allowance": 0.15,
  "housing.bore": {
    "op": "add",
    "args": [{"op": "div", "args": ["$shaft.diameter", 2]}, "$allowance"]
  },
  "bolt.radius": {"op": "add", "args": ["$housing.bore", 4]},
  "angle": 30,
  "bolt.x": {"op": "mul", "args": ["$bolt.radius", {"op": "cos", "args": ["$angle"]}]},
  "bolt.y": {"op": "mul", "args": ["$bolt.radius", {"op": "sin", "args": ["$angle"]}]}
}
```

Given this object as `raw`, increasing the shaft diameter to 14 mm updates all
five affected values in one pass. Use the resolved radii and coordinates to
drive the corresponding part features. Keep the original graph for future edits.

```python
from os_mech.parameters import dependencies, resolve_parameters

values = resolve_parameters(raw, {"shaft.diameter": 14})
assert values["housing.bore"] == 7.15
assert values["bolt.radius"] == 11.15
assert dependencies(raw)["bolt.x"] == [
    "allowance", "angle", "bolt.radius", "housing.bore", "shaft.diameter"
]
```

Each `$name` refers to one exact key in the same parameter object. The periods
above are ordinary name characters. Sharing parameters across parts requires
an explicit enclosing graph or passing its resolved values into the independent
part inputs. Separate reference designs retain their own scopes. A bare string
cannot declare a parameter. To copy an input as a derived value, use
`{"op":"add","args":["$name",0]}`.

| Operation | Arguments | Meaning |
| --- | --- | --- |
| `add`, `mul`, `min`, `max`, `hypot` | Two or more | Sum, product, minimum, maximum or Euclidean norm |
| `sub`, `div`, `pow` | `a`, `b` | Difference, quotient or real power |
| `abs`, `neg`, `sqrt` | One | Absolute value, sign reversal or nonnegative square root |
| `sin`, `cos`, `tan` | Angle in degrees | Trigonometric ratio, with exact quarter turns |
| `asin`, `acos`, `atan` | One | Principal angle in degrees |
| `atan2` | `y`, `x` | Direction of a nonzero vector in degrees |

All operands and results must be finite real numbers. Supply compatible units
yourself. A formula can nest up to 64 operation levels. Parameter declarations
can reference later declarations. The graph traversal works iteratively across
declarations. Unknown names and cycles identify the offending argument path.

`resolve_parameters` validates declarations, accepts overrides for independent
numbers only, then evaluates formulas with those inputs. A formula with constant
arguments is still derived. Invalid arithmetic such as a division by zero or
`tan(90)` raises `ModelError` at the expression. Plain text is never executed.
`dependencies` validates syntax and the graph without evaluating arithmetic.
It returns a sorted, deduplicated list of all transitive ancestors for every key.
