# Analytic point queries

`SolvePoint` searches a closed interval on a line, circle, ellipse,
parabola, or hyperbola. The result carries the curve parameter or parameter
range, the point at its start, and the Euclidean distance in model units.
Result order is increasing parameter. An unbounded line requires an
explicit finite search interval.
The same entry point supports [B-spline point queries](spline-point-queries.md).
A homogeneous spline with finite Cartesian controls and weights of one
strict sign uses an exact Cartesian rational B-spline with the same
parameters. This includes the ellipse seam used by the
[STEP revolution point-classification regression](step-sweeps.md).
Polyline queries use the exact degree-one spline and keep the segment
parameters. The [STEP polyline edge cases](step-exchange.md) exercise the
same path through vertex projection and B-rep ray hits.

| Query | Selection |
| --- | --- |
| `Closest` and `Farthest` | Evaluate interior extrema and qualifying interval endpoints. Keep the best and any equivalent extrema within the distance tolerance. An optional limit bounds closest distances from above or farthest distances from below. |
| `Normal` | Return stationary parameters, including a qualifying endpoint and both parameters at a periodic seam. |
| `Intersect` | Return qualifying local distance minima, including a one-sided minimum at a boundary, at or below the model-space tolerance. |

With `SingleResult`, closest, normal, and intersection queries select the
smallest distance and farthest selects the largest. An exact tie uses the
lowest parameter. A constant-distance solution, such as the projection of a
target on a circle axis, uses one range spanning the search interval.
For a regular `Line3d`, the STEP maximum operation selects the closer
endpoint. If both distances agree within the distance tolerance, it emits
the other endpoint first followed by the selected endpoint.
The parameter units follow the curve. A line segment and elliptical arc
use their unit-interval parameters. A circle, circular arc, and full
ellipse use radians. Open conics use their STEP parameters.

```csharp
var curve = new Parabola3d(Frame3d.Identity, focalDistance: 0.5,
    domain: new ParameterInterval(-3, 3));
var nearest = curve.SolvePoint(new Point3d(2, 0, 0.5),
    new CurvePointSearchOptions(CurvePointQuery.Closest, DistanceTolerance: 1e-8));
```

The implementation finds zeros of the displacement dotted with the curve
tangent. Lines use direct projection. Circles use the two radial directions.
Ellipses solve quartics in the tangent half-angle on each quadrant. Parabolas
solve a cubic in their STEP parameter. Hyperbolas solve quartics in the
negative exponential of the parameter magnitude on the two half-branches.
Derivative roots divide each polynomial into monotone intervals and expose
multiple roots. One-sided slope signs distinguish extrema from other
stationary points.
