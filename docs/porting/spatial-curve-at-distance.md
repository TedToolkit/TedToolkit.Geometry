# Spatial fixed-distance curve pairs

```csharp
var pairs = first.FindPairsAtDistance(second, 2.5,
    interval: new ParameterInterval(0.2, 0.8),
    otherInterval: new ParameterInterval(0.1, 0.9));
```

`CurvePairDistanceMatch` retains both original positions, parameters,
and knot sides. Results are ordered by the first and second start
parameters. Range endpoints bound a continuous correspondence, which
may vary nonlinearly. For a constant receiver span, the distance equation
applies over its interval. A point-sized interval on a nonconstant span
retains the tangent of the selected trace, including both one-sided
traces at a full positional break.

The search normalizes the control coordinates and bounds separation over
Bézier pairs. A straight receiver reduces to a curve-to-line distance
equation. A straight source allows elimination of its parameter and
isolation of the remaining roots in the Bernstein basis, including
higher-order tangencies. Parallel line pairs, translated traces in
parallel planes, coaxial arcs, spherical and cylindrical receivers, and
constant spans have additional paths for continuous solutions. General
curved pairs use two-variable refinement after subdivision.
An unresolved subdivision or arithmetic failure raises
`ArithmeticException`.
