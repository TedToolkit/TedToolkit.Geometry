# Signed connector angle minima

```csharp
var projection = PlaneProjection3d.Parallel(default, new Vector3d(0, 0, 1));
var minima = first.FindSignedAngleMinima(second, projection, new Vector3d(1, 0, 0),
    interval: new ParameterInterval(0.2, 0.8));
```

The candidates are endpoint and corner pairs, tangencies through those
boundary points, and projected common tangencies. The signed angle lies
in `(-π, π]`. An exact opposite direction has angle `+π`. A zero
projected connector has no direction. An interior crossing of the
angular branch cut does not create a tangent or boundary candidate.

`CurvePairAngleMinimum` records both parameter intervals, a witness
with original spatial points and sides, and the angle in radians. For
overlapping collinear intervals, a pair belongs to the range when its
projected connector is nonzero and has the reported orientation.
`angleTolerance` keeps candidates within a radian band above the
minimum. `singleResult` keeps the first result in ascending angle
and witness-parameter order.

The search compares the bounded corners of the projected curves and
uses their Bernstein tangent predicates and common-tangent solver for
the remaining candidates. Point-sized intervals preserve the available
one-sided traces. Parameter intervals can retain an entire depth-only
span or a straight projected contact. An arithmetic failure or unresolved
subdivision raises `ArithmeticException`.
