# Boundary-constrained point-cloud fitting

`BSplineSurface.FitFromBoundary` creates a spline surface from four
boundary curves and an ordered cloud of spatial samples. Orient the
bottom and top curves in increasing U and the left and right curves
in increasing V. A transverse first-partial field is a spline whose
XYZ values describe the derivative in the increasing fixed-axis
direction. A missing field leaves that derivative free in the final fit.

```csharp
var fit = BSplineSurface.FitFromBoundary(
    bottom, top, left, right, points, tolerance,
    new SurfaceBoundaryDerivativeFields(MinimumV: bottomPartialV));
```

When some fields are omitted, a provisional position-only fit
supplies the interior and unconstrained corner values for the
missing fields. The adjacent boundary tangent fixes each constrained
endpoint partial. The rate of the adjacent supplied field fixes
the corner's mixed UV partial where available. The four fields
then initialize a derivative-constrained Coons patch. A single-span
axis receives a midpoint knot before the final displacement solve
to give the interior support when both outer derivatives are locked.

The final result uses the [point-cloud shaping residual](surface-cloud-shaping.md).
Inspect `WithinTolerance` before consuming the fitted surface.
The result still contains a surface when fitting stalls, the cloud
has conflicting samples, or no interior projection is retained.
The boundary curves and fields are immutable.
