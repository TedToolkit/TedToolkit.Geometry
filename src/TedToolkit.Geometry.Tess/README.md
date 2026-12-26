# TedToolkit.Geometry.Tess

Generate indexed B-rep meshes for CAD applications. Share boundary samples across incident faces, configure sampling in model units and retain source topology information for downstream processing.

Targets .NET 10. The package family is in alpha preview and supported input domains are documented in the capability guide.

## Install

```sh
dotnet add package TedToolkit.Geometry.Tess --prerelease
```

## Quick start

```csharp
using TedToolkit.Geometry;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Tess;

var box = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 20, 30);
var record = BrepConverter.ToRecord(box);
var mesh = BrepTessellator.Tessellate(record, new BrepTessellationOptions(0.01));
Console.WriteLine(mesh.Triangles.Length);
```

The example tessellates a closed box with a requested chord tolerance of 0.01 model units and returns indexed triangles.

## Capabilities

| What you can do | How to start |
| --- | --- |
| Mesh a closed material boundary | `BrepTessellator.Tessellate` using fixed or adaptive edge sampling. |
| Mesh sheets, wires and isolated vertices | `TessellateAll` includes supported topology outside closed material boundaries. |
| Mesh a cylinder after STEP import | Set the chord tolerance in model units. For a certified cylinder at a closed seam, the mesher checks the support against each held boundary point before matching the endpoint in parameter space. |
| Work with partial geometry | `TessellateAvailable` retains the available supported faces and reports incomplete coverage as documented. |
| Control sampling and refinement | `BrepTessellationOptions` controls chord/facet angle, side lengths, face sizing and refinement limits. |
| Inspect the generated mesh | `BrepMesh` carries indexed vertices, triangles and source entity relationships, with supported mesh queries and measurements. |
| Reduce a triangle mesh | `MeshSimplification.CreateLevels` reduces indexed geometry and reports the sampled deviation in both directions for retained and omitted regions. |
| Compare a placed mesh | `BrepMesh.IsPlacedCopy` checks triangle indices and coordinates using source-span and normal tolerances. |

## Related packages

Tess depends on [TedToolkit.Geometry](https://www.nuget.org/packages/TedToolkit.Geometry), [TedToolkit.Geometry.Record](https://www.nuget.org/packages/TedToolkit.Geometry.Record) and [TedToolkit.Geometry.Convert](https://www.nuget.org/packages/TedToolkit.Geometry.Convert). Your renderer or exporter consumes the resulting indexed mesh.

## Further documentation

- [Tessellation and geometry model](https://github.com/TedToolkit/TedToolkit.Geometry/blob/development/docs/geometry-model.md#tessellation)
- [Hollow-cylinder construction and meshing](https://github.com/TedToolkit/TedToolkit.Geometry/blob/development/docs/porting/hollow-cylinder.md)
- [Repository overview](https://github.com/TedToolkit/TedToolkit.Geometry)

## License

[LGPL-3.0-only](https://github.com/TedToolkit/TedToolkit.Geometry/blob/development/LICENSE). Included license texts and notices identify the applicable third-party terms.
