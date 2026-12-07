# Spatial directed point queries

`BSplineCurve.SolveSpatialDirectedPoint` takes a line origin, a nonzero direction,
and an optional closed subinterval of the spline domain. It works with polynomial
and rational curves. `DirectedPointSolution` records the source parameter or
interval, the original 3D point at the start, its knot side, the signed distance
along the normalized direction, and the perpendicular distance to the line.

Given the offset `v = C(t) - origin` and the unit direction `d`, the signed
distance is `dot(v, d)` and the transverse residual is `length(cross(v, d))`.
Candidates are local minima of the transverse residual, including one-sided
minima at knots and eligible trimmed endpoints. The distance tolerance includes
its boundary and also controls longitudinal ties. The optional maximum distance
bounds the signed distance, subject to the same tolerance.

- `SignedMinimum` selects the smallest signed distance, which can be negative.
- `Ray` selects the smallest nonnegative signed distance.
- For a span with constant transverse separation, longitudinal extrema
  participate in selection. The ray also considers intersections with
  the plane through the origin perpendicular to the direction.
- A span with constant longitudinal and transverse distances can return a range.
  Results are ordered by source parameter, with an option to keep one best
  result.
