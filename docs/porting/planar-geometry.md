# Triangle and planar geometry

| Native operation | Managed API |
| --- | --- |
| `smgu_PolygonArea` | `PlanarGeometry.SignedPolygonArea` |
| `smgu_TriangleAreaSquared` | `Triangle3d.AreaSquared` |
| `smgu_TriangleDecomposition` | `Triangle3d.TryGetApex` |
| `smgu_TrianglePointDistance` | `Triangle3d.ClosestPointTo` |
| `smgu_VecLinCombTwoVectors` | `PlanarGeometry.TryDecomposeVector` |
| `smgu_ParallelogramCrossVectors` | `PlanarGeometry.TryGetParallelogramDiagonals` |
| `smgu_PlaneFromPoints` | `PlanarGeometry.TryGetPlaneBounds` |

## Coordinates, area, and distance

`SignedPolygonArea` closes the supplied boundary and sums the oriented
edge cross products dotted with the supplied normal. Reversing either the
winding or the normal reverses the sign. A nonunit normal scales the result.
Boundaries with fewer than three vertices have area zero.

A triangle's parameters `(u, v)` are the weights of its second and third
vertices, with first weight `1 - u - v`. The point query projects the input
onto the triangle plane using `TryDecomposeVector`. That routine solves
the native two-by-two dot product system and applies the same
coefficient-dependent determinant threshold. For a thin triangle with a
nonzero normal, the point query can recover coordinates from the normal
when the determinant cancels in the dot product system.

An interior projection supplies the closest point. For an exterior
projection or a collapsed triangle, the point query compares the closest
points on the three edges. The returned parameters reconstruct the reported
point through `Evaluate`. The native routine sometimes clamps the
coordinates independently at the first two edges, which can miss the
closest point on a skew triangle. In its collapsed case, it returns both
edge parameters even when the chosen point comes from just one of them.
The managed probe records both native outcomes and checks the corrected
point and parameters. `TryGetApex` retains the native side-length
tolerance, including the asymmetric handling of tangent triangles.

## Plane bounds and diagonals

`TryGetPlaneBounds` places the frame at the sample centroid and keeps the
supplied normal. Its X reference follows the vector from the first sample
distinct from the final sample toward the final sample. The method
returns fresh UV bounds and the maximum displacement beyond the native
zero tolerance. The managed implementation reuses the coordinate frame's
STEP orientation and plane projection methods.

Parallelogram diagonals follow the native scaled sum and difference of
the side vectors. The sine used for scale comes from the cross product
of the unit directions. Collinear directions yield failure in the managed
API. The pinned routine reports success on parallel and antiparallel
input, producing non-finite coordinates for the former and large finite
coordinates for the latter.

The pinned corpus has no dedicated executable regression entry for these
routines. The standalone probes provide the verification for this slice.
