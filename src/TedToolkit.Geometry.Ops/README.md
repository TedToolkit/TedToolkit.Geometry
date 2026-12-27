# TedToolkit.Geometry.Ops

Record-based CAD modeling and geometric queries for .NET applications. Apply supported modeling, analysis and construction operations to portable inputs and obtain portable results.

Targets .NET 10. The package family is in alpha preview and supported input domains are documented in the capability guide.

## Install

```sh
dotnet add package TedToolkit.Geometry.Ops --prerelease
```

## Quick start

```csharp
using TedToolkit.Geometry;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

var first = BrepConverter.ToRecord(
    BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 10));
var second = BrepConverter.ToRecord(
    BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new Vector3d(5, 0, 0)), 10, 10, 10));

var common = BrepOperations.Boolean(first, second, BrepBooleanOperation.Intersection);
Console.WriteLine(BrepConverter.ToKernel(common).GetVolume().ToString("F0")); // 500
```

The intersection is a 5 × 10 × 10 rectangular solid. Modeling inputs must satisfy the geometry and tolerances supported by the requested operation. Where available, use typed refusal and history results to handle unsupported inputs and track original entities.

## Capabilities

| What you can do | How to start |
| --- | --- |
| Run Boolean operations and edit topology | `BrepOperations` union, intersection, difference, split, sew and healing. [Solid operations](https://github.com/TedToolkit/TedToolkit.Geometry/blob/development/docs/capabilities.md#solids-and-topology) |
| Refit a group of spline faces | Supply face IDs from the input record to `BrepOperations.RefitSplineFaces`. Read the certified bounds in request order. On acceptance the report lists every affected edge once, with its movement bound and any measured angle. |
| Close a corner between two strips | Pick one free end from each strip in the input record. `BrepOperations.ExtendSheetCorner` preserves face order and keeps disconnected sheets separate. [Corner geometry](https://github.com/TedToolkit/TedToolkit.Geometry/blob/development/docs/capabilities.md#extend-two-adjacent-strips-to-a-corner) |
| Build and modify solids or sheets | Extrusions, revolutions, sweeps, lofts, rounds, chamfers, shell, thickening, draft and offsets. |
| Edit a portable T-spline | Use `SurfaceOperations.SplitTSplineCells`, `MoveTSplineControls` and `MergeTSplineCells` to keep local edits. Call `ToSplineSurface` when you need a complete tensor grid. |
| Extend a sheet edge | `BrepOperations.ExtendSheetFeature` returns the new record and any midpoint fallback. For a curved face, inspect `Result.ReturnCheck` for unresolved contact with the source. [Sheet extension](https://github.com/TedToolkit/TedToolkit.Geometry/blob/development/docs/capabilities.md#measure-a-sheet-extension) |
| Read a face control grid | Use `BrepOperations.ReadFaceControlNet` to inspect trim restrictions, tied poles and seams before choosing a control. [Control nets](https://github.com/TedToolkit/TedToolkit.Geometry/blob/development/docs/capabilities.md#inspect-the-support-of-a-face) |
| Replay a control point edit | Capture the moves with `BrepOperations.CreateFaceOffsetField` and apply them to a compatible body with `BrepOperations.ApplyFaceOffsetField`. The returned record retains the radial edge uses. |
| Enclose penetration depth | Call `BrepOperations.GetPenetrationDepth` with two closed solids, a positive tolerance and a work allowance. Use `IsResolved` before deciding whether the bracket is tight enough. Unsupported procedural surfaces can give no reading. |
| Measure a wall | Call `BrepOperations.GetAnalyticOffsetThickness` for the spacing of two supporting surfaces. Use `GetAnalyticOffsetRelation` to check a reading against a deviation budget. Call `GetOffsetWallRelation` to see which proof supports a reading. Use `GetOffsetSheetBound` to bound the error over the full surface charts. |
| Work with specialized geometry | Planar profiles (including cubic Bézier restriction checks), cell grids, form editing, sheet development, threads and weld-bead geometry within documented scope. |
| Evaluate and measure | Curves, arc length and midpoint, surfaces, body measures, spatial and ray bounds, classifications, contacts, face boundary extents, curvature radius, planar-edge tolerance and datum-plane distances with `PlaneDistanceOperations`. [Query scope](https://github.com/TedToolkit/TedToolkit.Geometry/blob/development/docs/capabilities.md#solid-queries-and-measurements) |
| Carry portable results | Operation records, history, defined tolerances and typed refusal outcomes where supported. |

## Related packages

Ops depends on [TedToolkit.Geometry](https://www.nuget.org/packages/TedToolkit.Geometry), [TedToolkit.Geometry.Record](https://www.nuget.org/packages/TedToolkit.Geometry.Record) and [TedToolkit.Geometry.Convert](https://www.nuget.org/packages/TedToolkit.Geometry.Convert). Use [TedToolkit.Geometry.Tess](https://www.nuget.org/packages/TedToolkit.Geometry.Tess) for tessellating the results.

## Further documentation

- [Capability index and operation-specific limits](https://github.com/TedToolkit/TedToolkit.Geometry/blob/development/docs/capabilities.md)
- [Geometry and topology model](https://github.com/TedToolkit/TedToolkit.Geometry/blob/development/docs/geometry-model.md)
- [Repository overview](https://github.com/TedToolkit/TedToolkit.Geometry)

## License

[LGPL-3.0-only](https://github.com/TedToolkit/TedToolkit.Geometry/blob/development/LICENSE). Included license texts and notices identify the applicable third-party terms.
