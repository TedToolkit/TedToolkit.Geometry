# Circle construction and circular arc projection

| SMLib symbol | Managed API |
| --- | --- |
| `smgu_CircleCenterFrom3Points` | `PlanarGeometry.TryGetCircleCenter` |
| `smgu_CircleFrom3Points` | `Circle3d.TryCreateThroughPoints` and `CircularArc3d.TryCreateThroughPoints` |
| `smgu_CircleFromPointsOneTangent` | `CircularArc3d.TryCreateFromStartTangent` |
| `smgu_CircleFromPointsTangents` | `CircularArc3d.TryCreateFromTangents` |
| `smgu_ArcSegmentPointDistance` | `CircularArc3d.ClosestPointTo` and `FarthestPointFrom` |

## Construction

`Circle3d` uses the XY plane of a right-handed frame. Angle zero is along the
frame's X axis and increasing angles turn toward Y. `CircularArc3d` stores an
inclusive forward interval of at most one turn. Its angles are in radians.
A full circle can use the interval from zero to `Math.Tau`.

The three-point construction solves the perpendicular bisectors using scaled
chords, with degeneracy measured relative to their lengths. The two-dimensional
form uses planar coordinates. The spatial form orients the frame from the
order of the samples. The same bisector calculation supplies the three-point
support sphere used by `Sphere3d.TryCreateEnclosing`. The pinned planar
routine rejects a valid uniformly small triangle in the `center.small` fixture.

The single-tangent constructor returns the arc and the homogeneous middle
control of its rational quadratic. Both endpoint weights are one. A semicircle
has exactly zero middle weight and retains a finite weighted position. The
pinned routine approximates this with weight `1e-12` and a large Cartesian
control. The managed constructor also rejects a zero tangent and a coincident
pair, both of which take the native semicircle branch.

For two tangents, the first point and tangent and the end point define the
candidate circle. The test at the end measures the angle between tangent
lines, independent of the supplied end tangent's sign. The requested angular
tolerance is in radians. Parallel tangent directions use the native rejection
rule. The `two.major` fixture uses a positive sweep so the arc follows the
start tangent. The `two.skew` fixture rejects a native result whose end point
lies outside the returned circle plane.

## Point projection

The nearest and farthest queries return the angle in the arc interval, the
point evaluated at that angle, and the distance to that point. They find the
radial or antipodal angle in the frame's XY plane and compare the endpoints
when no equivalent angle falls inside the interval. Targets on the circle axis
and zero-radius circles use the angular midpoint.

In the pinned farthest query, the distance formula still uses the nearest-side
cosine after the angle is turned by half a revolution. For some intervals the
endpoint comparison also selects the wrong endpoint. Six fixtures capture the
native angle and distance and validate the corrected managed extrema.
A translated near-axis fixture verifies that a measurable in-plane offset
selects a radial angle. A zero-radius fixture verifies the midpoint tie rule.

## Differential verification

The pinned corpus has no dedicated executable entry for these five utility
routines. `TestSmCreateCircle` exercises the B-spline-producing API and belongs
to Batch 03's exact spline construction work.
