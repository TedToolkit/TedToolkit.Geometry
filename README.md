# TedToolkit.Geometry

TedToolkit.Geometry provides a managed double-precision geometry kernel and companion CAD libraries for .NET 10. Build and query boundary representations (B-reps), work with curves and surfaces, exchange portable geometry and STEP models, mesh solids, and solve sketch constraints.

The package family is in alpha preview. The [capability index](docs/capabilities.md) describes supported shapes, operations and limits. [SolidCore migration and verification](docs/porting/solidcore.md) records the implementation's algorithm baseline and evidence.

## Packages

Choose the package for your workflow. NuGet installs its required companion packages as dependencies.

| Package | Use it for | Guide |
| --- | --- | --- |
| [TedToolkit.Geometry](https://www.nuget.org/packages/TedToolkit.Geometry) | Runtime geometry, topology, construction, evaluation and measurements | [Geometry](src/TedToolkit.Geometry/README.md) |
| [TedToolkit.Geometry.Record](https://www.nuget.org/packages/TedToolkit.Geometry.Record) | Portable versioned geometry, B-rep and operation records | [Record](src/TedToolkit.Geometry.Record/README.md) |
| [TedToolkit.Geometry.Convert](https://www.nuget.org/packages/TedToolkit.Geometry.Convert) | Runtime/record conversion, supported STEP, CADIR and legacy BREP exchange | [Convert](src/TedToolkit.Geometry.Convert/README.md) |
| [TedToolkit.Geometry.Ops](https://www.nuget.org/packages/TedToolkit.Geometry.Ops) | Record-based CAD modeling and geometric queries | [Ops](src/TedToolkit.Geometry.Ops/README.md) |
| [TedToolkit.Geometry.Tess](https://www.nuget.org/packages/TedToolkit.Geometry.Tess) | Shared-edge tessellation and indexed meshes | [Tess](src/TedToolkit.Geometry.Tess/README.md) |
| [TedToolkit.Geometry.Sketch](https://www.nuget.org/packages/TedToolkit.Geometry.Sketch) | Planar and spatial geometric and dimensional constraints | [Sketch](src/TedToolkit.Geometry.Sketch/README.md) |

## Quick start

Create a .NET 10 console project and install the tessellation package, which includes the geometry and conversion dependencies.

```sh
dotnet new console -f net10.0 -o GeometryQuickstart
cd GeometryQuickstart
dotnet add package TedToolkit.Geometry.Tess --prerelease
```

Replace `Program.cs` with the following example.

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

Run `dotnet run -c Release`. The first line is `6000` cubic model units, followed by the indexed mesh triangle count.

## Documentation

- [Documentation guide](docs/README.md) for workflows and architecture
- [Geometry model](docs/geometry-model.md) for B-rep topology, trims and tessellation
- [Capability index](docs/capabilities.md) for geometry and operation-specific support
- [STEP exchange](docs/porting/step-exchange.md) for file import/export
- [Sketch solver guide](docs/sketch/porting.md) for headless constraints

## Build and test from source

Clone the repository with its SolidCraft submodule, then use the .NET 10 SDK for the managed build.

```sh
git clone --recurse-submodules https://github.com/TedToolkit/TedToolkit.Geometry.git
cd TedToolkit.Geometry
dotnet build TedToolkit.Geometry.slnx -c Release
dotnet run --project tests/TedToolkit.Geometry.Tests -c Release --no-build
dotnet run --project tests/TedToolkit.Geometry.Sketch.Tests -c Release --no-build
```

For an existing checkout, initialize the pinned submodule with `git submodule update --init -- externals/solidcraft`. For a focused run, append `-- --treenode-filter '/*/*/EvaluateDerivativesTests/*'` to the Geometry test command. The managed build and saved-fixture tests do not require a Rust build.

The [SolidCore porting guide](docs/porting/README.md) describes reference captures and Release evidence. See the [contributor and agent instructions](AGENTS.md) for coordination.

## License

TedToolkit.Geometry releases from this revision onward are licensed as a whole
under the [GNU Lesser General Public License, version 3 only](LICENSE)
(`LGPL-3.0-only`), which incorporates the [GNU General Public License,
version 3](COPYING).

Existing grants and third-party terms remain in effect for the material they
cover. See the [Apache License, version 2.0](LICENSES/Apache-2.0.txt) and
[NOTICE](NOTICE) for the Apache-licensed source and test material and its
attribution. Earlier releases remain available under their published terms.
