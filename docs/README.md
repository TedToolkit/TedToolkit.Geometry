# Geometry documentation

Start with the [quick start](../README.md#quick-start) to build a solid
and measure its volume. Use the guides below as you need them.

| I want to | Start here |
| --- | --- |
| Build, measure, and mesh a solid | [Hollow-cylinder example](porting/hollow-cylinder.md) |
| Evaluate a spline or find a supported operation | [Spline example](capabilities.md#evaluate-a-curve) and [capability index](capabilities.md) |
| Import or export STEP geometry | [STEP exchange](porting/step-exchange.md) |
| Understand bodies, trims, and mesh output | [Geometry and topology](geometry-model.md) and [tessellation](geometry-model.md#tessellation) |
| Work with Sketch constraints | [Sketch solver guide](sketch/porting.md) |
| Know which project to reference | [Project responsibilities](architecture/geometry-kernel.md) |
| Contribute a SolidCore port | [Porting workflow](porting/README.md#batch-workflow) and [verification ledger](porting/solidcore.md) |

## Build and test

From the repository root, use the .NET 10 SDK to initialize SolidCraft for
the test fixtures and build both Geometry and Sketch.

```sh
git submodule update --init -- externals/solidcraft
dotnet build TedToolkit.Geometry.slnx -c Release
dotnet run --project tests/TedToolkit.Geometry.Tests -c Release --no-build
dotnet run --project tests/TedToolkit.Geometry.Sketch.Tests -c Release --no-build
```

The [Ubuntu Release workflow](../.github/workflows/build.yml) runs both suites
with saved observations. For a focused Sketch run, use its test project
without `--no-build`.

## Regenerate SolidCore reference observations

Use `dotnet run --project build/Geometry.Reference -c Release -- --help`
for current, Sketch, and historical captures. The [porting guide](porting/README.md#rust-reference-build-lifecycle)
describes the pinned toolchain and how to compare fresh observations.

## Upstream references

[SolidCraft](../externals/solidcraft) is the Git submodule under `externals/`.
Its vendored `solidcore/` tree supplies Geometry's source inventory and test
assets. The legacy live comparison job prepares its own pinned historical
source under `.reference/`. See the [pin transition](porting/README.md#solidcore-pin-transition)
for the remaining work on current live comparisons. Geometry uses its own
NuGet version to describe the managed API and its release maturity.
