# Signed directed curve-pair minima

`BSplineCurve.FindSignedDirectedMinima` ranks projected connectors
that are parallel to a specified direction. Each result retains the
original spatial witnesses and their knot sides. The signed distance is
the component of `secondPoint - firstPoint` along the normalized
in-plane direction.

```csharp
var plane = PlaneProjection3d.Parallel(default, new Vector3d(0, 0, 1));
var minima = first.FindSignedDirectedMinima(second, plane, new Vector3d(0, 1, 0),
    options: new CurvePairSignedMinimumOptions(DistanceTolerance: 1e-6, DistanceLimit: -0.25),
    interval: new ParameterInterval(0.2, 0.8));
```

A negative value means the second point lies behind the first along
the query direction. Reversing the direction changes the sign at each
aligned pair and can select a different minimum. For example, a signed
gap that increases from `-0.8` to `0.4` has a forward minimum of
`-0.8` and a reverse minimum of `-0.4`.

`DistanceLimit` is a signed upper bound. `DistanceTolerance` expands
the bound and keeps local minima within the tolerance of the best
signed distance. `SingleResult` keeps the first result in signed
distance and parameter order. Continuous equal-distance solutions
return paired intervals or independent contact parameters.
