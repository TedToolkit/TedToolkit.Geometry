# Helix fitting

`BSplineCurve.FitHelix` fits a cubic helix starting on the positive X side
of the base of the axis, with height increasing along positive Z.
Equal radii yield a cylindrical helix. Different radii yield a conical
helix with radius linear in height. Fractional turns and both winding
directions are supported. `FitHelixSegment` places the same fit in a
`Frame3d` and supports a conical tip at either end.

Both functions return a `HelixFitStatus` and a curve on `[0, 1]` upon
success. Failure clears the output. The world-axis factory preserves the
native range checks for origin, extents, height, radii, turns, and tolerance.
The placed fit supports a zero radius at one end and treats radii below
`1e-7` as zero, following the native fitter. A fit starts with a limit of
994 spans. If its radial error still exceeds the tolerance, the kernel
estimates the next span count from the fourth root of twice the error
divided by the tolerance, then checks the new spline. The limit is
65,536 spans. Input validation and fitting failure have separate statuses.

The port uses a clamped cubic through uniformly spaced analytic helix
samples, with exact analytic derivative conditions at both ends. It seeds
the span count from the turn count, then doubles it while the midpoint
radial check requires refinement, until it reaches the initial limit. The shared
spline collocation solver uses a simple knot at each interior sample.
Axial control coordinates are set from the scaled Greville abscissae
to reproduce height as a linear function of the spline parameter before
placement.

The final check compares sampled spline points with the analytic helix
at the same local axial height. It measures the full three-dimensional
residual relative to the axis origin, preserving deviations that would
otherwise disappear when rounded to large world coordinates. The check
uses a dense grid with at least 24 samples per spline span.

## Place a helix on a face

Pass a cylindrical or conical wall with a rectangular parameter domain.
Use `HelixInput.Turns` to wind over the available height or `HelixInput.Pitch`
to keep the rise per turn. With both specified, check the resulting height
before fitting because the end can extend past the selected face.

```csharp
var body = BrepPrimitives.CreateCylinder(default, 10, 40);
var request = new HelixRequest(HelixInput.Turns, Turns: 10);
if (body.PlaceHelix(new(0), request, out var placed) is null &&
    placed is not null && placed.Fit(out var path) == HelixFitStatus.Success &&
    path is not null)
{
    var span = new DatumCurveSpan(path, 0, 1);
    var middle = DatumCurveQueries.GetPointAtFraction(span, .5);
    var section = DatumConstruction.PlaneFromNormal(middle.Point, middle.Tangent);
}
```

`PlaceHelix` returns a reason if it cannot determine the placement.
The operation fit accepts up to 124 turns. The direct spline fitter
accepts up to 124.25 turns. At the midpoint, the section's Z axis follows
the forward tangent. Check `middle.ErrorBound` for the station certificate.
