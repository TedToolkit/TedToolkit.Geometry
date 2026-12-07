# Spline-surface planarity

The default tolerance, `1e-12`, selects the SMLib rule
`1e-12 * (1 + longest projected interval)`. Other finite, nonnegative
tolerances are absolute model distances. The comparison is strict and
zero tolerance therefore returns `false`. The overload that provides a
plane and deviation returns both values even when the net exceeds tolerance.

```csharp
var isPlanar = surface.IsPlanar(out var plane, out var deviation, tolerance: 1e-6);
var pointIsPlanar = surface.IsPlanarPoint(u, v);
```
