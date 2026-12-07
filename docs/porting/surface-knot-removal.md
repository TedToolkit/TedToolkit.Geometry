# Surface knot removal

```csharp
var (afterSingle, singleCount) = surface.RemoveKnotV(vKnot, tolerance: 1e-4, count: 3);
var (simplified, removedU, removedV) = surface.RemoveKnots(1e-4,
    removeU: false, protectedKnotsV: [vToKeep]);
```

The tolerance is a finite, nonnegative Euclidean deviation at
corresponding UV parameters. Each accepted candidate is measured against
the original input of that call. An attempt that may change shape is
accepted only if it meets the bound, subject to double-precision roundoff.
A no-op returns the original instance.
