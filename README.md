# TedToolkit.Geometry

TedToolkit.Geometry is a pure C# geometry library for .NET 10. CAD applications
can construct and measure B-reps, evaluate curves and surfaces, exchange
geometry, and generate indexed meshes.

## Quick start

From a checkout of this repository, use the .NET 10 SDK to create a console
app and reference the projects used by the example.

```sh
dotnet new console -f net10.0 -o ../GeometryQuickstart
dotnet add ../GeometryQuickstart/GeometryQuickstart.csproj reference src/TedToolkit.Geometry/TedToolkit.Geometry.csproj src/TedToolkit.Geometry.Convert/TedToolkit.Geometry.Convert.csproj src/TedToolkit.Geometry.Tess/TedToolkit.Geometry.Tess.csproj
```

Replace `../GeometryQuickstart/Program.cs` with the following code.

```csharp
using TedToolkit.Geometry;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Tess;

var box = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 20, 30);
var record = BrepConverter.ToRecord(box);
var mesh = BrepTessellator.Tessellate(record);
Console.WriteLine(box.GetVolume().ToString("F0"));
Console.WriteLine($"Mesh triangles: {mesh.Triangles.Length}");
```

Run `dotnet run --project ../GeometryQuickstart -c Release`. The first line is
`6000`, followed by the number of mesh triangles.

## Choose a project

| Project | Use it for |
| --- | --- |
| `TedToolkit.Geometry` | Geometry and B-rep topology, evaluation, construction, and measurement |
| `TedToolkit.Geometry.Record` | Portable geometry, topology, and operation records |
| `TedToolkit.Geometry.Convert` | Kernel and Record conversion, legacy BREP, and STEP exchange |
| `TedToolkit.Geometry.Ops` | Record-based operations such as rounds, chamfers, Booleans, offsets, and thread queries |
| `TedToolkit.Geometry.Tess` | Indexed mesh generation from portable geometry |
| `TedToolkit.Geometry.Sketch` | Geometric and dimensional constraints for sketches |

Use the [capability index](docs/capabilities.md) and [porting ledger](docs/porting/solidcore.md)
for supported input shapes and operation-specific limits. The ledger tracks
the SolidCore migration and the frozen candidates used for verification.

## Build and test from source

The repository tests use saved reference data and fixtures from the pinned
SolidCraft submodule. From the repository root, run the following commands.

```sh
git submodule update --init -- externals/solidcraft
dotnet build TedToolkit.Geometry.slnx -c Release
dotnet run --project tests/TedToolkit.Geometry.Tests -c Release --no-build
dotnet run --project tests/TedToolkit.Geometry.Sketch.Tests -c Release --no-build
```

For a focused run, append `-- --treenode-filter '/*/*/EvaluateDerivativesTests/*'`
to the Geometry test command. The managed build and saved-fixture tests do not
require a Rust build.

## Documentation

- [Documentation guide](docs/README.md) for runnable examples and architecture.
- [STEP exchange](docs/porting/step-exchange.md) for import and export.
- [SolidCore porting guide](docs/porting/README.md) for contributor workflow and batch receipts.
- [Contributor and agent instructions](AGENTS.md) for coordination and verification.

## Agent skill

`TedToolkit.Geometry` ships the `use-tedtoolkit-geometry` skill inside its NuGet package (`skills/use-tedtoolkit-geometry/`). Install it into a consumer repository with `dotnet-package-skills install`.

## License

TedToolkit.Geometry releases from this revision onward are licensed as a whole under the [MIT License](LICENSE).

Existing grants and third-party terms remain in effect for the material they
cover. See the [Apache License, version 2.0](LICENSES/Apache-2.0.txt) and
[NOTICE](NOTICE) for the Apache-licensed source and test material and its
attribution. Earlier releases remain available under their published terms.
