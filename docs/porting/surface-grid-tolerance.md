# Toleranced rectangular grid fitting

`BSplineSurface.ApproximateGridToTolerance` fits a rectangular point grid
with V varying fastest. It takes a nonnegative model-space tolerance and
returns a clamped polynomial B-spline on the unit square with the requested
U and V degrees.

```csharp
var fit = BSplineSurface.ApproximateGridToTolerance(points, countU, countV,
    degreeU: 3, degreeV: 3, tolerance: 0.001,
    knotStrategy: SurfaceGridKnotStrategy.ClusterSampleParameters);
```

The fit starts with a tensor-product interpolant at averaged chord-length
sites and defaults to degree two in each direction. It ranks candidate
knots by the maximum control-line removal residual. A removal is
accepted when the accumulated sample bounds stay within the error budget.
When both axes have the same lowest rank, V is tried first.

The wrapper's fit without a tolerance is available through
[`ApproximateGrid`](surface-grid-fitting.md), using the sample count as
the control count on each axis.
