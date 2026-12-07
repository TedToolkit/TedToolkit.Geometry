# Homogeneous curve control nets

`HomogeneousBSplineCurve` stores each control as a `HomogeneousPoint3d`
containing its weighted XYZ coordinates and its weight. The constructor
accepts finite signed and zero weights, expanded knots, unclamped ends,
and full interior knot multiplicity. A degree-zero net represents a
piecewise constant curve. `FromCompactKnots` adds one copy of the outermost
knot at either end for positive-degree expert data with those entries omitted.

```csharp
var semicircle = new HomogeneousBSplineCurve(2,
    [new(new(1, 0, 0), 1), new(new(0, 1, 0), 0), new(new(-1, 0, 0), 1)],
    [0, 0, 0, 1, 1, 1]);

var midpoint = semicircle.EvaluateJet(0.5);
```

`EvaluateHomogeneous` returns the numerator and weight at a parameter,
including at a pole. Cartesian methods evaluate and differentiate the
quotient from the selected side. `TryEvaluate` reports failure when the
evaluated weight is zero or the projection exceeds the range of double.
The throwing variants use `ArithmeticException`. This also applies to
indeterminate projections with a zero numerator and weight.

The evaluator uses double significands and separate binary exponents for
intermediate products, quotients, and derivative factors. `EvaluateHomogeneous`
rounds its individual components to double. Cartesian evaluation can
retain a finite quotient when these rounded components would underflow.
Derivatives above the polynomial degree follow the rational quotient;
the output buffer is written only after a successful evaluation.

`BSplineCurve.ToHomogeneousCurve` multiplies each Cartesian control by
its weight and uses weight one for polynomial controls.
`TryToBSplineCurve` projects the controls of a positive-degree net with
one strict weight sign and returns a positive-weight representation.
[Homogeneous curve editing](curve-homogeneous-editing.md) covers inserting
knots, splitting, and reversing these raw nets.
[Homogeneous extraction and elevation](curve-homogeneous-ranges.md)
covers clamped subcurves and degree elevation.
