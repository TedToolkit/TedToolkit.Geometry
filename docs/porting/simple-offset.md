# Simple spline offsets

`BSplineCurve.CreateSimpleOffset` returns a fitted spline and the largest
sampled deviation from its directional offset. It preserves the original
parameter domain. Positive distance offsets to the right of the curve
viewed along the reference normal. Interior knots require geometric
tangent continuity.

```csharp
var inferred = curve.CreateSimpleOffset(distance: 0.25);
var matched = curve.CreateSimpleOffset(new Vector3d(0, 0, 1),
    distance: -0.25, tolerance: 0.001, matchParameterization: true);
```

`CurveOffsets.CreateSimple` also accepts analytic segments, circles, and
ellipses. `CurveOperations.OffsetCurve` applies the same operation to a
portable curve record. It translates segments exactly, changes analytic
circle radii directly, and fits noncircular ellipses as splines. An analytic
circle with resulting radius below minus the fitting tolerance is rejected.
A radius from minus the tolerance up to the tolerance collapses to a
degree-one constant spline on [0, 1], with the upper boundary excluded.

## SolidCore verification

The [portable offset tests](../../tests/TedToolkit.Geometry.Tests/PortableCurveOffsetTests.cs)
compare with [pinned Rust observations](../../tests/Reference/section_blend.solidcore.json)
for horizontal and vertical segments, circle enlargement and collapse,
noncircular ellipse and cubic spline fitting, and refusal of negative
radius and tangent discontinuity. The fitted trace comparison samples
both curves and checks the closest distance to the opposite trace.
