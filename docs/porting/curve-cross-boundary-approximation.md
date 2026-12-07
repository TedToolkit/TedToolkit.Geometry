# Cross-boundary field fitting

`BSplineCurve.FitCrossBoundaryDerivativeField` fits new endpoint rates
to a polynomial spline of transverse vectors. It preserves the endpoint
vectors and active parameter interval. Specify the rates in the original
parameter units and the angular tolerance in radians.

```csharp
var fitted = field.FitCrossBoundaryDerivativeField(startRate, endRate,
    angularToleranceRadians: 2 * Math.PI / 180);
```

The managed fit clamps unclamped fields to their active interval. It can
elevate low-degree fields to cubic when the two endpoint edits would
otherwise share controls. Zero tolerance permits edits that already pass
the exact direction check. Edits that need a positive refinement
distance at zero tolerance fail. A zero vector and a nonzero vector
require a tolerance of π radians to be considered equivalent in the
control direction check.
