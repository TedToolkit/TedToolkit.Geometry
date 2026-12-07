# Spatial signed directed minima

```csharp
var minima = first.FindSpatialSignedDirectedMinima(second, new Vector3d(1, 0, 0),
    new CurvePairSignedMinimumOptions(DistanceTolerance: 1e-6, DistanceLimit: -0.25));
```

`CurvePairSignedMinimum` retains the original parameters, points, and
knot sides. A positive distance points along the supplied direction.
Reversing the direction changes the sign and can select a different
minimum. `DistanceTolerance` selects minima in a band above the best
value and expands an optional signed upper bound. The separate
`transverseTolerance` controls the allowed projected contact gap.
The reported distance is the longitudinal component even for a
contact admitted by transverse tolerance.

The solver reuses the bounded intersection and tangency paths on
the projected traces. It partitions coincident traces into coordinate
monotone spans and uses the planar aligned solver to minimize the
longitudinal separation along each correspondence. A span that
projects to a point contributes its longitudinal extrema or a
constant range. Range endpoints preserve reversed and nonlinear
parameter correspondence. Independent intervals are marked with
`HasIndependentParameters`. Arithmetic failures and unresolved
subdivisions raise `ArithmeticException`.
