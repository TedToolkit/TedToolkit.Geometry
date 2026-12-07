# Spatial curve-pair extrema

```csharp
var nearest = first.FindMinima(second,
    new CurvePairMinimumOptions(DistanceTolerance: 1e-6, DistanceLimit: 2.0),
    interval: new ParameterInterval(0.2, 0.8));
var farthest = first.FindMaxima(second, new CurvePairMaximumOptions(SingleResult: true));
```

Each curve can be restricted to a closed interval. A point-sized interval
at a positional break evaluates both sides. The result retains the original
3D positions, parameters, and knot sides. Equal-distance families can be
returned as paired ranges or, when both curves are constant, as the
product of their respective intervals. `DistanceTolerance` controls the
band of local extrema relative to the best distance and expands an optional
upper or lower distance bound. `SingleResult` keeps the best response,
breaking exact ties by the start parameters.

The solver normalizes 3D control coordinates to a shared origin and scale.
It combines convex-hull pruning, constrained endpoint searches, and
subdivision and refinement of common normals. It handles parallel segment
minima, coaxial circular extrema, and translated coincident traces in
parallel planes without sampling the complete correspondence. Arithmetic
failures and unresolved subdivisions raise `ArithmeticException`.
