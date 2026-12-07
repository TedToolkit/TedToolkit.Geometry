# Line, segment, and plane queries

| Native operation | Managed API |
| --- | --- |
| `smgu_LinePointDistance`, `smgu_LineClosestPoint` | `Line2d.ClosestPointTo`, `Line3d.ClosestPointTo`, and `Line3d.ClosestParameterTo` |
| `smgu_LineLine2dIntersect`, `smgu_LineLineClosestPoint` | `Line2d.TryIntersect` and `Line3d.TryGetClosestParameters` |
| `smgu_LinePlaneIntersect` overloads | `Line3d.TryIntersectPlane`, including coordinates in a skew plane basis |
| `smgu_LineLineAtDistance` | `Line3d.TryGetParametersAtDistance` |
| `smgu_SegmentPointDistance`, `smgu_IsPointOnSegment` | `LineSegment3d.ClosestPointTo` and `Contains` |
| `smgu_SegmentPointAngleDegToPerp`, `smgu_SegmentPoint2DSide` | `AngleFromPerpendicular` in radians and `GetSideInXY` |
| `smgu_SegmentSegmentClosestPoint`, `smgu_SegmentSegmentIntersect` | `GetClosestPairs` and `Intersect` |
| `smgu_SegmentSegmentProjectedIntersect`, `smgu_SegmentSegmentPerpspectiveIntersect` | `TryIntersectProjected` for parallel and perspective projections |
| `smgu_PlaneEvaluatePoint`, `smgu_PlaneDropPoint`, `smgu_PlanePointDistance` | `Frame3d.EvaluatePlane`, `Frame3d.DropToPlane`, and `PlaneProjection3d.TryGetPlaneDistance` |
| `smgu_PointProjectToPlane`, `smgu_VectorProjectToPlane`, `smgu_PointPerspectiveToPlane`, `smgu_VectorPerspectiveToPlane`, `RotateProjectPointToPlane` | `PlaneProjection3d.TryProjectPoint` and `TryProjectVector` |

## Parameters and results

[`Line2d`](../../src/TedToolkit.Geometry/Line2d.cs) and
[`Line3d`](../../src/TedToolkit.Geometry/Line3d.cs) use a natural parameter
whose unit displacement is the supplied direction. Point-to-line projection
uses the origin for negligible directions. A unique crossing or common
perpendicular requires nondegenerate directions and the native parallelism
threshold. The equal-angle distance construction preserves the four native
pairs in their original order, including repeated solutions.

[`LineSegment3d`](../../src/TedToolkit.Geometry/LineSegment3d.cs) places its
start at zero and end at one. Closest-point queries clamp to that interval.
A pair query uses a two-slot caller buffer and can retain two candidates
within tolerance. Segment intersection returns up to two points on the
first segment, including the endpoints of an overlap. The parallel and
perspective intersection APIs return parameters on the projected chords.
Projection can collapse a whole segment to one point in the plane.

The pinned segment-pair routine leaves the distance slot unwritten when a
segment degenerates to a point. The managed result includes the distance
computed from the returned parameter pair. A perspective projection at
the eye plane can produce non-finite coordinates with native success
status. The managed `Try` projection reports failure for an undefined or
non-finite result. The same projection formulas now serve the global solver
and pseudobox basis projection.

The pinned corpus has no dedicated regression entry for these routines.
The line-pair utility call in `my_test_curve_properties` belongs to a
graphics diagnostic within the curve-property regression. This slice
uses standalone probes and adds zero TUnit cases.
