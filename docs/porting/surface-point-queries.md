# Global surface-point queries

```csharp
SurfacePointSolution[] normals = surface.SolvePoint(target,
    new SurfacePointSearchOptions(SurfacePointQuery.Normal, DistanceLimit: 0.1));
SurfacePointSolution[] farthest = surface.SolvePoint(target,
    new SurfacePointSearchOptions(SurfacePointQuery.Farthest, SingleResult: true));
```

Closest and farthest queries return extrema in the supplied distance
band around the best value. The distance limit is an upper bound for
closest and normal queries and a lower bound for farthest queries.
The tolerance expands the bound. Normal queries retain perpendicular
connectors at the stationary locations they find. Intersection
queries retain constrained local minima of distance within tolerance.
`SingleResult` selects the best component and preserves its range.

The point search reuses the tensor Bézier patches and derivative
bounds from the [bounded point drop](surface-point-drops.md).
It prunes farthest-point searches using the largest distance among
the patch controls. Candidate extrema are checked along admissible
parameter directions at edges, corners, and knot joins. Continuous
families supported by the result type include equidistant edges,
constant rectangular patches, and the angular extent of an axial
cylinder query. General nonrectangular stationary loci require a
separate parameter-space representation.
