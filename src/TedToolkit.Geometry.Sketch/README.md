# TedToolkit.Geometry.Sketch

Solve geometric and dimensional constraints on planar CAD sketches and spatial wires. Submit headless geometry and constraint requests, then inspect solved positions, remaining freedom and diagnostic results.

Targets .NET 10. The package family is in alpha preview and supported input domains are documented in the capability guide.

## Install

```sh
dotnet add package TedToolkit.Geometry.Sketch --prerelease
```

## Quick start

```csharp
using TedToolkit.Geometry;
using TedToolkit.Geometry.Sketch;

SketchPoint2d[] points =
[
    new(new Point2d(0, 0), IsFixed: true),
    new(new Point2d(3, 1))
];
PointConstraint2d[] constraints = [new(PointConstraintKind.Horizontal, 0, 1)];

var result = SketchConstraintSolver.Solve(points, constraints);
Console.WriteLine(result.Succeeded); // True
Console.WriteLine(result.Points[1].Position.Y);
```

The first point stays fixed and the second is constrained horizontally with it. The Y coordinate becomes zero within solver tolerance. Check the result before accepting edits.

## Capabilities

| What you can do | How to start |
| --- | --- |
| Solve point, segment and round geometry | `SketchConstraintSolver.Solve` with points, curves and geometric relations. |
| Apply geometric and dimensional constraints | Supported distances, angles, coincidence, tangency, alignment, symmetry, equal measures and radius constraints. |
| Edit constraints and inspect degrees of freedom | `SketchSolveRequest2d` for complete requests, parameter updates and temporary targets, with result diagnostics. |
| Work with complex sketches | Supported analytic and spline entities, linked geometry, patterns, offsets and continuation. |
| Solve spatial wires | Set a segment perpendicular to a plane or constrain an arc endpoint or spline control leg to a plane, line or circle. Call `SketchConstraintSolver.ResolveWireTangent` to select the contact before solving. [Sketch solver guide](https://github.com/TedToolkit/TedToolkit.Geometry/blob/development/docs/sketch/porting.md) |

### Keep references through edits

For a model arc, pass the supporting circle and the two ordered trim
points to `WireReference3d.FromCircularEdge`. Use `FromEdgeEndpoint` with
the edge slot and the selected end in a coincident constraint. Rebuild the
source edge in that same slot on a resize. The solver can select the
contact before the two endpoints meet.

To follow a curved face, project the current face with
`SketchConstraintSolver.TryProjectCurvedFace` and call `TryRebindProjectedFace`
with the previous link and the new request. Source addresses follow the
segment, circle and arc arrays in that order. When a silhouette completes
the boundary, the solver matches the resulting contour geometrically.

- To offset several connected curves, call `SketchConstraintSolver.SelectOffsetWalk` with the original picks. Use the returned walk's `TryReplay` to build one side or both. Read the surviving outputs on each side separately. An inside corner can omit a short segment that the outside still uses. A freeform chain keeps the complete input during trimming.
- To offset several independent groups in one edit, call `SketchConstraintSolver.TryReplayOffsetGroups` with the picks and the original eligible curves. Read output addresses from `result.Groups` against `result.Geometry`. Each walk uses the initial curve pool, even if an earlier copy touches a later pick. A failed side discards the complete edit.
- Use `TryReplayOffsetLadder` to make successive copies at equal spacing. Pass `instances` from 1 to 100. Every side follows its own previous output. Inspect `failedInstance` if a step runs out of room. On success, `result.Rungs` records each group, instance, driver and output side in creation order.
- Run `SketchConstraintSolver.TryReduceOffsetChain` before assigning output IDs. For an inside offset that skips a short segment, keep the surviving sources in order. Rebuild the association if the segment later has room again.
- Use `TryRebindProjectedFace` to refresh an unnamed, closed ring made of circular arcs. When only the seam changes, references keep the saved arc boundaries. Named references continue to follow their edge correspondence.
- For a spatial segment or arc, pass the start and end fractions of the cut to `SketchConstraintSolver.TrimWire`. Use the returned point and constraint maps to update selections. A middle cut produces two survivors.

## Related packages

Sketch depends on [TedToolkit.Geometry](https://www.nuget.org/packages/TedToolkit.Geometry). Host applications supply resolved references and manage document identity, pointer input, selection and editing controls.

## Further documentation

- [Sketch solver guide and verified behavior](https://github.com/TedToolkit/TedToolkit.Geometry/blob/development/docs/sketch/porting.md)
- [Geometry project responsibilities](https://github.com/TedToolkit/TedToolkit.Geometry/blob/development/docs/architecture/geometry-kernel.md)
- [Repository overview](https://github.com/TedToolkit/TedToolkit.Geometry)

## License

[LGPL-3.0-only](https://github.com/TedToolkit/TedToolkit.Geometry/blob/development/LICENSE). Included license texts and notices identify the applicable third-party terms.
