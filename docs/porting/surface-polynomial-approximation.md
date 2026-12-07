# Polynomial approximation of rational surfaces

`BSplineSurface.ApproximateAsPolynomial` builds a clamped polynomial
bicubic over the source's active UV domain. It takes a finite positive
tolerance in model units.

```csharp
var polynomial = rationalSurface.ApproximateAsPolynomial(0.001);
```
