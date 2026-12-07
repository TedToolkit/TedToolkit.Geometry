# Directed curve-pair maxima

`BSplineCurve.FindDirectedMaxima` finds the longest projected connectors
parallel to a chosen direction. It uses the same transverse alignment
as the [directed minimum query](directed-curve-minima.md). Each result
retains the spatial witnesses, original spline parameters, and knot sides.

```csharp
var plane = PlaneProjection3d.Parallel(default, new Vector3d(0, 0, 1));
var maxima = first.FindDirectedMaxima(second, plane, new Vector3d(0, 1, 0),
    options: new CurvePairMaximumOptions(DistanceTolerance: 1e-6, DistanceLimit: 0.25),
    interval: new ParameterInterval(0.2, 0.8));
```

The solver projects the supplied direction onto the plane and
normalizes it. Distance is the absolute longitudinal separation.
`DistanceTolerance` retains maxima within a band below the best
distance and reduces the optional lower `DistanceLimit`.
`SingleResult` keeps the first maximum in descending distance and
ascending parameter order. Equal-distance ranges return their paired
endpoints. When both projected witnesses stay fixed over parameter
intervals, the two parameters can vary independently.
