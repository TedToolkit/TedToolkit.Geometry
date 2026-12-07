# Projected curve-pair maxima

```csharp
var projection = PlaneProjection3d.Parallel(default, new Vector3d(0, 0, 1));
var maxima = first.FindProjectedMaxima(second, projection,
    new CurvePairMaximumOptions(DistanceTolerance: 1e-6, DistanceLimit: 0.25),
    interval: new ParameterInterval(0.2, 0.8));
```

`DistanceTolerance` retains local maxima within that many model units below
the best. It also lowers `DistanceLimit` by the same amount. With
`SingleResult`, the search returns the best candidate in descending distance
and ascending parameter order. `CurvePairMaximum` retains both spatial points,
parameters, and knot sides. The reported distance uses their projected
separation. Range endpoints describe the extent of an equal-distance family.
For opposite concentric arcs, the matching parameter can vary nonlinearly.
When both parameters are independent, the range represents their interval
product.

The solver shares normalized Bézier span geometry with projected minima.
It handles straight and collapsed projections directly and searches each
curved span boundary for constrained extrema. The interior search uses
span bounds, stationary common normals, and curvature tests to exclude
minima and saddles. A point-sized interval at an interior positional break
includes both one-sided limits. The solver bounds subdivision work and throws
`ArithmeticException` if it cannot resolve the result within double precision.

## Certified isolated maxima

`CertifiedProjectedCurveMaxima.FindAll` and the portable Ops entry points
implement SolidCore's complete finite maximum sets for affine pairs,
identical splines in one continuous knot span, and identical open
noncircular ellipse arcs. Affine corner
classification encloses the two inward derivatives. The spline path
bounds each projected coordinate derivative throughout the union of the
requested intervals before admitting opposite corners.

The query retains maxima in a caller-specified distance band and applies
an optional lower cutoff. It refuses continuous sets and unresolved
signs or cutoff comparisons. The projection normal is normalized so the
distance stays in model units. Each witness retains its original spatial
point and parameter. The general spline entry point above supports
continuous results.

The [TUnit differential tests](../../tests/TedToolkit.Geometry.Tests/OpsTests/CertifiedProjectedCurvePairTests.cs)
compare the isolated sets and refusals with the pinned SolidCore capture.

### Identical open ellipse arcs

`FindAllOnEllipseArc` takes one portable ellipse and a signed angular
sweep. Each search interval and returned parameter is a fraction of
that sweep. The Kernel entry point accepts two identical
`EllipticalArc3d` definitions, including reversed traversal.

The certificate proves the projected ellipse is regular and noncircular.
It checks strict corners, isolates edge stationary maxima with interval
Newton, and pairs opposite major-axis roots in the interior. It keeps
the root bracket's objective enclosure separate from the feasible
witness's arithmetic enclosure. Degenerate or circular projections,
closed seams, distinct arcs, and unresolved endpoint roots are refused
by the certified ellipse path.

The [ellipse TUnit cases](../../tests/TedToolkit.Geometry.Tests/OpsTests/CertifiedEllipseMaximumTests.cs)
compare spatial witnesses with pinned Rust because its rational spline
uses a different parameterization. The managed analytic diameter
certificate closes two interior cases where Rust's rational enclosure
exceeds the feasible witness's enclosure. Independent closed forms and
projected stationarity checks verify these two cases.

## Certified single maximum

`CertifiedProjectedCurveMaxima.FindMaximum` and its portable Ops entry
point search the complete clipped parameter product. Lines, Hermite
cubics, analytic circles and ellipses, polylines, and clamped
positive-weight splines supply the definition enclosures. Analytic
conics retain their managed parameters.

Every discarded box has a proven upper bound within the final feasible
witness's arithmetic enclosure. The search uses monotone-coordinate
contraction and intersects direct and centered squared-distance bounds.
The distance tolerance applies to the optional lower cutoff. Disjoint
domains and proved cutoff exclusions return null. Unresolved boxes or
cutoff comparisons produce a refusal.

The [single maximum TUnit tests](../../tests/TedToolkit.Geometry.Tests/OpsTests/CertifiedProjectedMaximumTests.cs)
compare the fixed SolidCore witnesses and refusal cases, including
multiple knot spans, interior extrema, a rational curve, a Hermite
cubic, and a conic endpoint.
