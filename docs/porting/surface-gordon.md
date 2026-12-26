# Gordon surfaces

## Certified curve networks

`BSplineSurface.CreateCertifiedGordonSurface` fits two ordered families of
polynomial B-splines with one isolated intersection per curve pair. It
returns the surface, the common parameter sites in both directions, and a
distance bound for the full original input curves. Equal-weight curves
are accepted as polynomial splines. A skewed family can be reparameterized
with a monotone cubic and refitted with 8 to 64 subdivisions per crossing
interval. The resulting surface is accepted after the original curves are
certified within the requested tolerance. Missing, multiple, unordered,
or endpoint-short crossings have typed diagnostics.

`BrepOperations.CreateGordonSheet` wraps the same surface in a portable
one-face sheet with exact isoparametric boundaries. The pinned Rust tests
verify aligned and refitted networks, including surface positions,
crossing refusals, and sheet topology. [SolidCore parity ledger](solidcore.md)

### Inspect a failed boundary fit

When a spline solve fails, catch `GordonNetworkException` and check
`Reason == GordonNetworkFailure.FitFailed`. The `FitFailure` property
identifies a singular system, unresolved knots or a nonfinite control.
The original arithmetic error is available through `InnerException`.

`UCurveIndex` and `VCurveIndex` refer to the input order. A shared solve
leaves both indices empty. For a derivative field across a conditioned
boundary, `IsCrossTangentFit` identifies the role of that boundary curve.
Use the other refusal reasons to diagnose crossing geometry or an
insufficient fitting tolerance. A larger geometric tolerance may leave a
singular interpolation matrix unchanged.

## Prepared and automatic fitting

`BSplineSurface.CreateGordonSurface` fits a polynomial tensor-product
surface through two ordered families of crossing spline curves. U-directed
curves are ordered by their V positions, and V-directed curves by their U
positions.

```csharp
var surface = BSplineSurface.CreateGordonSurface(curvesAlongU, curvesAlongV);

var preparedSurface = BSplineSurface.CreateGordonSurface(
    preparedCurvesAlongU, preparedCurvesAlongV, parametersU, parametersV);
```

The first overload finds isolated curve-pair intersections and works on
the unit square. It averages the normalized crossing parameters for each
direction and reparameterizes each curve piecewise linearly to those
sites. The outer crossings bound the fitted part of each curve. A
collapsed curve uses proportional positions along its parameter domain
and projects its point onto the other curve. Missing or out-of-order
crossings are rejected. Crossings are found on the original curves.
The automatic overload approximates rational curves before alignment
using one millionth of the mean sampled length of the two central curves
as the tolerance. The prepared overload accepts polynomial curves.
[Polynomial approximation of rational curves](curve-polynomial-approximation.md)
