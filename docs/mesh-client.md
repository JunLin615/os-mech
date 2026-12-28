# Picking from a detached mesh client

The [example client](../examples/mesh_client.py) reads one [observation](observation.md)
and finds the nearest triangle along a world-space half-line. It runs with Python's
standard library alone. Only the export and the CAD query require OS Mech.

## Query a bore

From a checkout with the CLI installed, export the plate and query its central bore.
The origin lies inside the hole, 2 mm above the lower face.

```sh
os-mech observe examples/plate.json --out mesh.json
python -I -S examples/mesh_client.py mesh.json --origin 0 0 2 --direction 1 0.2 0
```

For an `ok` result, use the returned zero-based `triangle` as `I` and the three
`weights` in their original order as `A B C`. Keep their full precision. Use the
original design and observation. Omit `--instance` for a single part. For an
assembly, supply the returned instance ID and reproduce the original joint pose.

```text
os-mech pick DESIGN mesh.json [--instance NAME] --triangle I --weights A B C
```

For this plate, the mesh point can be slightly inside the 11 mm bore radius.
The CAD query projects that point to the trimmed cylinder. Check its own status
before using the result. The projection can be ambiguous even after a unique mesh hit.

## Interpreting the response

| Status | Exit | Meaning |
| --- | ---: | --- |
| `ok` | 0 | A unique triangle interior. The result includes `observation_id`, `instance`, `triangle`, `weights`, approximate `mesh_point_mm` and distance from the origin in `distance_mm`. |
| `miss` | 1 | No triangle intersects the forward half-line. |
| `error` | 2 | Invalid input, a changed packet or an unreadable file. |
| `ambiguous` | 3 | Inspect `reason` and `candidates`. No triangle is selected. |

The direction must be nonzero and need not have unit length. The client tests both
sides, includes distance zero and scans all triangles. It uses rational arithmetic
on the decoded coordinates for intersection tests. A weight at most 10⁻¹² marks
a triangle boundary, including an internal diagonal. A coplanar intersection
is ambiguous. Distances within 10⁻⁹ mm absolute or 10⁻¹² relative of the first
hit count as tied. Overlapping instances remain separate candidates.

Use this example for selection only. The mesh is approximate, and a closest-face
projection need not lie on the original half-line. Engineering acceptance and optical
tracing require their own calculations. The packet content ID detects accidental
changes and provides no authentication.

To use the client elsewhere, copy the script and packet together. To remove the
adapter from a checkout, omit the script and its [dedicated tests](../tests/test_mesh_client.py).
The engine and the observation tests run independently of the adapter.
