# Spline-surface normal bounds

The spline normal evaluator tries limiting directions at singular samples.
Unavailable directions are skipped. With no available directions the
result is `Empty`. Directions on opposite sides of the pole can yield
`Unbounded`, the full sphere in `PolarBox3d`.

An initialized hint with a basis supplies one rotation axis. The query
uses the second axis when the hint's U angle span is wider than its V
span, and the first axis otherwise. It compares both constructions with
the same input directions and uses the hint when the solid angle is
smaller by more than `1e-12` steradians. A planar point result keeps its
default basis. [Polar-box coordinates and states](polar-box.md).

```csharp
PolarBox3d normalBounds = surface.GetNormalDirectionBounds();
PolarBox3d clipped = surface.GetNormalDirectionBounds(uvBounds, normalBounds);
```
