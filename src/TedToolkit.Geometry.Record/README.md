# TedToolkit.Geometry.Record

Portable, versioned CAD geometry, topology and operation data for .NET. Use it at serialization and application boundaries where callers need a shared geometry contract.

Targets .NET 10. The package family is in alpha preview and supported input domains are documented in the capability guide.

## Install

```sh
dotnet add package TedToolkit.Geometry.Record --prerelease
```

## Quick start

```csharp
using System.Text.Json;
using TedToolkit.Geometry.Record;

CurveRecord curve = new SegmentRecord(new(0, 0, 0), new(10, 0, 0));
curve.ValidateStructure();

string json = JsonSerializer.Serialize(curve);
var restored = JsonSerializer.Deserialize<CurveRecord>(json)!;
restored.ValidateStructure();
Console.WriteLine(restored is SegmentRecord); // True
```

The segment retains its portable curve type and endpoint coordinates after JSON exchange. For a `BrepRecord`, `ValidateStructure` checks its version, references and basic finite-value requirements. Full geometric validation is available through the kernel conversion.

## Capabilities

| What you can do | How to start |
| --- | --- |
| Store curves and surfaces | Analytic and spline curve records, surface records and parameter/trim intervals. |
| Preserve an editable T-spline | `TSplineSurfaceRecord` stores the degree, knot lines, grid runs, control positions and rational weights. Serialize as `SurfaceRecord` to include the `tSpline` type tag. |
| Replay a T-spline sheet | `TSplineSheetDefinitionRecord` stores the editable local cage, its origin and all three authored axes. Save the occurrence transform with the containing component. |
| Store B-rep structure | `BrepRecord`, vertex/edge/loop/face/shell/region tables, orientation and tolerance metadata. |
| Exchange operation data | Portable profiles, measures, modeling inputs, history, results and typed refusal records. |
| Compose feature lineage | `BrepHistory.SubstituteOperands` composes originating histories in source order with canonical face and edge lineage. |
| Validate portable data | `ValidateStructure` checks supported record structure before consumption. [Record model](https://github.com/TedToolkit/TedToolkit.Geometry/blob/development/docs/geometry-model.md) |

## Related packages

Record has no dependency on the Geometry kernel. Use [TedToolkit.Geometry.Convert](https://www.nuget.org/packages/TedToolkit.Geometry.Convert) to construct records from kernel geometry or restore them as managed B-reps and [TedToolkit.Geometry.Ops](https://www.nuget.org/packages/TedToolkit.Geometry.Ops) to perform record-based operations.

## Further documentation

- [Geometry and topology model](https://github.com/TedToolkit/TedToolkit.Geometry/blob/development/docs/geometry-model.md)
- [Project responsibilities](https://github.com/TedToolkit/TedToolkit.Geometry/blob/development/docs/architecture/geometry-kernel.md)
- [Repository overview](https://github.com/TedToolkit/TedToolkit.Geometry)

## License

[LGPL-3.0-only](https://github.com/TedToolkit/TedToolkit.Geometry/blob/development/LICENSE). Included license texts and notices identify the applicable third-party terms.
