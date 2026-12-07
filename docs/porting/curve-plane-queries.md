# Curve-plane queries

`BSplineCurve.IntersectPlane` returns isolated crossings and contacts as points
in the source parameterization. Coplanar stretches return parameter ranges.
At a spatial break, the left and right knot limits can contribute distinct
contacts at the same parameter.

`ClassifyAgainstPlane` returns a signed partition into negative, coplanar, and
positive regions. A contact or spatial break can separate adjacent regions.
`CutWithPlane` extracts each positive interval, including its boundary contacts,
with the original degree and parameterization. A positive-side tangency can
separate two retained pieces. An isolated contact contributes no curve piece.

All three operations accept a closed subinterval and normalize the plane normal.
On a Bézier span with positive weights, the product of each control weight and
signed plane height gives the homogeneous numerator for its intersections.
Derivative roots isolate tangencies as well as crossings. An optional
model-space `coplanarTolerance` accepts a whole span when its control heights
lie within tolerance. Isolated roots and signed regions use the plane itself.
