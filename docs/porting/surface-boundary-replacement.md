# Surface boundary replacement

```csharp
var adjusted = surface.WithBoundaryCurve(
    SurfaceBoundarySides.MaximumV, newBoundary, affectedFraction: 0.25, knotTolerance: 0);
```

The default `1e-8` knot tolerance aligns nearby knots along the edge; that
alignment can also change geometry outside the band. Use zero to preserve
distinct knots and confine the geometric change to the band. Polynomial
inputs use weight one when paired with a rational input. A full interior
knot break in the replacement is outside the continuous surface contract.
An arithmetic exception reports a result that cannot be represented with
finite controls and positive weights.
