# Line and arc fitting

`BSplineCurve.TryApproximateWithLinesAndArcs` converts a polynomial or
rational spline into ordered `LineArcFitPiece` values. Each piece carries its
source parameter interval and an oriented `LineSegment3d` or `CircularArc3d`.
`StartsChain` identifies the first piece of the fit and each new chain after a
position break. The intervals cover the input domain in order. Evaluate each
primitive in its own domain, using the unit interval for a line or radians
for a circular arc.

```csharp
if (curve.TryApproximateWithLinesAndArcs(out var pieces, tolerance: 0.001))
{
    foreach (var piece in pieces)
    {
        var start = piece.Geometry.EvaluateJet(piece.Geometry.DomainStart, SplineKnotSide.Right).Position;
        Console.WriteLine($"{piece.SourceInterval.Min:g} {start}");
    }
}
```

The fitting code cuts at position breaks and repeated knots where one-sided
tangents are undefined or turn by more than one degree. It tests a
chord and a single tangent-matched arc before constructing a biarc. The
biarc uses equal tangent distances at its endpoints and aligned tangents
at the shared point. If a candidate exceeds the fit tolerance, subdivision
retries each half. Both the distance from source samples to the fitted
primitive and the distance from primitive samples to the source tessellation
contribute to acceptance. The checks estimate geometric deviation by sampling.
The piece limit, a point-sized control net, or insufficient numerical resolution
can cause failure. On failure the returned array is empty.

| Behavior | Pinned C++ | C# |
| --- | --- | --- |
| Existing line or circular curve | The core produces no output. The SM_API wrapper returns a spline copy. | A single oriented analytic primitive represents the tested line, arc, and full circle inputs. |
| Mixed or curved output | Adjacent arcs can be packed as spans in one quadratic spline. | Each line or arc carries its own analytic domain and source interval. |
| Tolerances | The SM_API wrapper fixes the line limit at `0.001`. The core fits arcs with ten times the line limit. | The caller can set both limits. Omitted arc tolerance uses the line value. Set `arcTolerance` to `10 * tolerance` to use the native ratio. |
| Subdivision | Uses native interior line recognition and validates piecewise fits against sampled polylines. | Uses parameter bisection and checks deviation in both directions for each candidate. Output subdivisions can differ. |
