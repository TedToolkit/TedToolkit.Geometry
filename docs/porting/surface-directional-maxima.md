# Directional surface maxima

```csharp
var maxima = surface.FindDirectionalMaxima(new Vector3d(0, 0, 1),
    new SurfaceDirectionalSearchOptions(CoordinateTolerance: 1e-7),
    new Bounds2d(0.1, 0.1, 0.9, 0.9));
```

Direction magnitude has no effect. Reversing it finds the opposite
support. `CoordinateTolerance` keeps equivalent or nearby maxima
and expands an optional signed lower bound.
`SingleResult` keeps one best component with its full extent.
The result is ordered by lower UV and then by upper UV.

The search projects the original Cartesian control points along the
unit direction and translates and scales their signed coordinates
before solving. It preserves the rational weights and original
knot domains. Bernstein control values bound the scalar objective
over clipped Bézier patches. Scalar derivative roots give boundary
candidates, and two-parameter derivative equations refine interior
maxima. The rational coefficient ratios can certify independence
along either axis. General curved stationary loci remain open.

## Verification

Nine cases agree on their isolated witnesses, including rational,
clipped, and point-sized searches. Ten cases verify full components
where the pinned solver returns one sample. These include planar edge
and rectangular supports, four boundary components of a reversed dome,
two equally high strips, and a crease line. Two cases verify lower
bounds ignored by the pinned solver, including a negative bound.
