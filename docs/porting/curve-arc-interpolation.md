# Circular arc interpolation

`BSplineCurve.TryInterpolateCircularArcs` constructs a clamped quadratic
NURBS on `[0, 1]` through ordered spatial samples. The spans describe
circular arcs or straight lines. Consecutive spans share a tangent
direction at each join and may have different speeds.

```csharp
var success = BSplineCurve.TryInterpolateCircularArcs(points, out var curve,
    SplineInterpolationParameterization.ChordLength);
```

The default estimator uses Akima's four-chord stencil. Set
`ArcInterpolationTangentEstimation.Bessel` to use the tangents of local
quadratic interpolants. Both support uniform, chord-length, and
centripetal spacing between span endpoints, including intermediate biarc
joins. When the input ends are closer than `1e-7` model units, the
estimator wraps the neighboring samples and retains both endpoint values.

The construction solves for equal tangent handle lengths in the generic
biarc. Parallel tangents and a tangent sum perpendicular to the chord
use the corresponding piecewise constructions. A quadratic arc's weight
is the ratio of its chord length to the sum of its two tangent handle
lengths. Interior knots occur twice. Forward collinear runs can share
a straight span. Two distinct samples define one straight span.
Coincident neighbors or an unusable tangent estimate return `false`.
