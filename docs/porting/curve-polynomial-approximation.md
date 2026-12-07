# Polynomial approximation of rational curves

`BSplineCurve.ApproximateAsPolynomial(tolerance)` returns a cubic
B-spline with the source curve's active parameter domain. The tolerance
is a model-space distance at corresponding parameter values. It applies
throughout the domain, including both sides of an interior break.

```csharp
BSplineCurve cubic = rationalCurve.ApproximateAsPolynomial(1e-5);
Point3d point = cubic.Evaluate(rationalCurve.DomainStart);
```

The managed fit preserves the two one-sided endpoint jets at a
crease. In the recorded corner case, the native cubic fit smooths
the corner and reaches a deviation of `2.46e-3` for a tolerance
of `1e-4`. The managed sampled deviation is `5.05e-5`.

## Verification

The automatic [Gordon network builder](surface-gordon.md) uses the
same approximation for rational sections. Its native comparison
measures positions and first partials because knot removal can retain
different control nets within the approximation budget. The focused
curve and rational-network probes supplement the original TUnit mapping.
