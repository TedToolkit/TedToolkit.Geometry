# TedToolkit.Geometry

TedToolkit.Geometry is a pure C# geometry kernel for .NET 10. Build and
measure 3D solids, work with curves and surfaces, and generate meshes for
CAD applications.

## Quick start

From the repository root, use the .NET 10 SDK to create a console app
and reference the kernel project.

```sh
dotnet new console -f net10.0 -o ../GeometryQuickstart
dotnet add ../GeometryQuickstart/GeometryQuickstart.csproj reference src/TedToolkit.Geometry/TedToolkit.Geometry.csproj
```

Replace `../GeometryQuickstart/Program.cs` with the following code.

```csharp
using TedToolkit.Geometry;

var box = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 20, 30);
Console.WriteLine(box.GetVolume().ToString("F0"));
```

Run `dotnet run --project ../GeometryQuickstart -c Release`. The app prints `6000`.

## What you can do

- [Build and measure solids](docs/capabilities.md#solids-and-topology), including supported sweeps, rounds, and Boolean operations.
- [Evaluate and edit curves and surfaces](docs/capabilities.md#evaluate-a-curve), including B-splines and NURBS.
- [Read and write STEP geometry](docs/porting/step-exchange.md) and [generate indexed meshes](docs/geometry-model.md#tessellation).
- [Solve geometric and dimensional constraints](docs/sketch/porting.md) in Sketch.

## Documentation

- [Documentation guide](docs/README.md) for examples, project boundaries, and build instructions.
- [Capability index](docs/capabilities.md) for supported operations and their input limits.
- [SolidCore porting guide](docs/porting/README.md) for contributors and verification details.

## License

[Apache-2.0](LICENSE). See [NOTICE](NOTICE) for source and test attribution.
