# Curve point drops

`ICurve3d.DropPoint` finds one closest, normal, or intersection solution on a
bounded B-spline or supported analytic curve. The result uses the curve's own
parameterization. Supply a search interval for an infinite line.

A finite seed is clamped to the search interval and used for a local solve.
A failed local solve or a local intersection outside the distance tolerance
triggers the global search. An equidistant global interval contributes its
first parameter.

Set `InwardDirection` to enable endpoint snapping. A projection is near an
endpoint when their spatial separation is strictly below the distance tolerance.
A nearby endpoint qualifies when the inward tangent has a nonnegative dot
product with the supplied direction. The lower endpoint takes priority if both
qualify. When a projection is near an endpoint and each nearby endpoint fails
the direction check, the result retains the projection and leaves `Solution`
null. The intersection tolerance applies to the projection before snapping.

`CurvePointDropResult.Projection` gives the point and distance before snapping.
`Solution` gives the accepted point, parameter, evaluation side, and actual
distance at that point. For a failed seeded intersection, `Projection` can
report the local point that exceeded the tolerance.

```csharp
var drop = curve.DropPoint(target, new CurvePointDropOptions(
    DistanceTolerance: 0.01,
    InitialParameter: seed,
    InwardDirection: new Vector3d(1, 0, 0)));

if (drop.Solution is { } result)
{
    var parameter = result.Parameters.Min;
    var gap = result.Distance;
}
```
