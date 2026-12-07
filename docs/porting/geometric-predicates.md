# Curve contact, polyline bends, and cone predicates

| SMLib symbol | Managed API |
| --- | --- |
| `smgu_ClassifyTolerantIntersection` | `CurveIntersectionContact.TryClassify` |
| `smgu_IsDogLeg` in 2D and 3D | `PolylineGeometry.IsDogLeg` overloads |
| `smgu_ConesAreDisjointPerpen` | `DirectionalConeGeometry.ArePerpendicularlyDisjoint` |

## Local curve contact

The query takes two positions with first and second parametric derivatives.
A gap up to the spatial tolerance qualifies as a crossing. If both
tangent lines are defined, the angle between those lines is compared
with `atan(tolerance / 5)` to identify tangency. A parallel or antiparallel
tangent qualifies at zero tolerance. Stationary samples can still qualify
as point contacts.

The result also reports whether the gap exceeds
`1e-12 * (1 + largest absolute component of first position + largest absolute component of second position)`.
The gap is stationary when it is numerically zero or perpendicular to
all available tangents within angular roundoff. These flags are available
even for disjoint samples.

The pinned coincidence branch constructs osculating circles and calls a
gap routine, then returns without assigning its coincident class. A
straight evaluation can trigger an error in that call because the
osculating circle has a zero normal. The managed implementation handles
straight evaluations directly. Parallel straight local approximations
qualify as coincident when the positions pass the distance test. A
straight and a curved evaluation can remain tangent.

For curved tangent evaluations, the osculating center is the point
offset along the principal normal by the radius of curvature. Circles
with parallel plane normals use the exact directed gap in both directions,
given by the Euclidean combination of axial gap and planar separation
plus radius difference. For tilted planes the classifier uses the larger
of the [two sampled gaps](circle-analysis.md). Osculating coincidence
describes the local approximations at the two evaluated positions.

## Four-point dog-leg

Both policies require each outer edge to be within the bend tolerance
of perpendicular to the middle edge. The middle edge must be nearly
parallel to the endpoint chord. Both angle comparisons are strict.
The 2D overload also requires the directed headings of the first and
last edges to agree within the parallel tolerance. The 3D overload
retains the spatial policy and accepts some chains with opposed outer
headings. Default tolerances correspond to 35 and 45 degrees, expressed
in radians. The managed computation retains these tests under uniform
rescaling, including very small nonzero edges.

## Perpendicular cone separation

The inputs are two nonzero axes and their half-angles. Perpendicularity
remains possible if the deviation of the axis angle from a right angle
is covered by the sum of the two half-angles. The predicate certifies
separation only when the deviation exceeds that sum by more than the
native `1e-6` radian margin. Axis magnitudes do not affect the result.
