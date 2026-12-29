# TedToolkit.Geometry.Convert

Convert between managed geometry and portable B-rep records, with supported STEP and legacy BREP exchange. Use it where CAD models cross file, service or application boundaries.

Targets .NET 10. The package family is in alpha preview and supported input domains are documented in the capability guide.

## Install

```sh
dotnet add package TedToolkit.Geometry.Convert --prerelease
```

## Quick start

```csharp
using TedToolkit.Geometry;
using TedToolkit.Geometry.Convert;

var box = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 20, 30);
var record = BrepConverter.ToRecord(box);
var restored = BrepConverter.ToKernel(record, validateTopology: true);
Console.WriteLine(restored.GetVolume().ToString("F0")); // 6000
```

The round trip preserves the supported geometry and topology of the box. Passing `validateTopology: true` requests geometric topology checks while restoring the kernel body.

## Capabilities

| What you can do | How to start |
| --- | --- |
| Move between runtime and portable geometry | `BrepConverter`, `CurveConverter` and related converters preserve supported geometry, trim and identity data. |
| Round-trip a T-spline cage | `SurfaceConverter.ToRecord` and `ToKernel` preserve short grid lines, hidden controls and weights. [Portable example](https://github.com/TedToolkit/TedToolkit.Geometry/blob/development/docs/capabilities.md#keep-an-editable-junction-or-build-a-sheet) |
| Rebuild a placed T-spline | Save the local cage and feature frame with `SurfaceConverter.ToSheetDefinition`. Use `ReadSheetDefinition` to resume editing or `RebuildTSplineSheet` to construct the sheet. |
| Keep drawing elevation in DXF | Read text with `DxfSpatialAssembly.Read`. Check `Skipped` for unsupported entity counts. Use `GetWires(byLayer: true)` to group wire pieces by layer and `GetXYBounds()` for placement. |
| Read and write STEP | Supported analytic and spline bodies, topology, units, product identifiers, material information and transparent body/face colors. [STEP exchange](https://github.com/TedToolkit/TedToolkit.Geometry/blob/development/docs/porting/step-exchange.md) |
| Read legacy BREP and CADIR geometry | Supported native/legacy record representations and their documented limits. |
| Exchange operation and domain data | Converters cover profile, surface, thread, weld and other supported geometry records. [Capability index](https://github.com/TedToolkit/TedToolkit.Geometry/blob/development/docs/capabilities.md) |

When a record contains cavities, `BrepConverter.ToKernel` uses region adjacency and certified volume signs to correct reversed cavity walls. Inspect the original record to see the shell directions stored in the file.

After STEP import, check each body’s `Notes` for edges that lie off their faces. Use `Record.Edges` to inspect individual tolerances, including allowances for fitted trims.

## Related packages

Installing Convert brings in [TedToolkit.Geometry](https://www.nuget.org/packages/TedToolkit.Geometry) and [TedToolkit.Geometry.Record](https://www.nuget.org/packages/TedToolkit.Geometry.Record). Use [TedToolkit.Geometry.Ops](https://www.nuget.org/packages/TedToolkit.Geometry.Ops) to perform modeling through the record boundary.

## Further documentation

- [STEP exchange scope and examples](https://github.com/TedToolkit/TedToolkit.Geometry/blob/development/docs/porting/step-exchange.md)
- [Geometry record and orientation model](https://github.com/TedToolkit/TedToolkit.Geometry/blob/development/docs/geometry-model.md)
- [Repository overview](https://github.com/TedToolkit/TedToolkit.Geometry)

## License

[LGPL-3.0-only](https://github.com/TedToolkit/TedToolkit.Geometry/blob/development/LICENSE). Included license texts and notices identify the applicable third-party terms.
