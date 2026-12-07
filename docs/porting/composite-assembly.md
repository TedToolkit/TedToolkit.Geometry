# Assemble composite curves

`CompositeCurve3d.BuildFromCurves` assembles unordered 3D B-splines and
NURBS into open chains and closed loops. Inputs retain their original
control nets and parameter intervals. Each input occurrence can appear once,
including when the same spline reference occurs at several input indices.
The output composites carry the traversal direction and stored distance
at each joint. The first and last ends of an open chain have no joint.

```csharp
var chains = CompositeCurve3d.BuildFromCurves(splines,
    samePointTolerance: 1e-5, lineBridgeTolerance: 1e-3);
```

The first unused input seeds a chain in its forward direction. The builder
extends the tail with the closest available endpoint, then extends the head.
A tie selects the earlier input index and then its natural start endpoint.
The search considers distances up to the join limit. The builder partitions
the resulting order at distances equal to the limit and tests each partition
for closure. The traversal may be spatial or planar.

| Endpoint gap | Result |
| --- | --- |
| Strictly below `samePointTolerance` | Keep the original segment endpoints and record their distance. |
| At or above `samePointTolerance` and strictly below the enabled bridge limit | Insert a degree-one spline on `[0, 1]` and record zero at its two joints. |
| At or above the join limit | End the chain or leave its closing seam open. |

The join limit is `lineBridgeTolerance` when supplied, otherwise
`samePointTolerance`. The builder can close a single source, with a
bridge when needed. An isolated curve whose five-chord sampled length falls
below `samePointTolerance` is omitted. An empty input has an empty result.
