# Curve list deduplication

`CurveDeduplication.RemoveDuplicates` returns the surviving curve
instances in input order. It accepts curves with finite natural domains,
including heterogeneous `ICurve3d` inputs. The input collection and
survivor domains are preserved. Null entries are skipped.

```csharp
var unique = CurveDeduplication.RemoveDuplicates(intersectionCurves);
```

An affine change of domain preserves normalized sample correspondence.
Traversal reversal or a nonlinear change in speed can change the
comparison. A distinct feature between sampling sites can fall outside
the test. Use the sampling rule for the same intersection cleanup
semantics as the pinned implementation.

## Verification

The managed API skips a singleton null slot. The native routine returns
early for a singleton array and leaves the slot present. Direct
deduplication cases run in the differential probe. The original B-rep
intersection regressions retain their full-workflow TUnit mappings.
