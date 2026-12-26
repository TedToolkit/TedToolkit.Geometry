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
| Choose a NuGet package | [Package guides](../README.md#packages) and [project responsibilities](architecture/geometry-kernel.md) |
| Contribute a SolidCore port | [Porting workflow](porting/README.md#batch-workflow) and [verification ledger](porting/solidcore.md) and [active migration batches](porting/solidcore-0c742e1.md#dependency-aware-migration-batches) |

## Build and test

Follow the [repository build and test commands](../README.md#build-and-test-from-source)
for both managed suites. The [Ubuntu Release workflow](../.github/workflows/build.yml)
runs them with saved observations. Use the [batch receipt workflow](porting/README.md#release-batch-receipts)
to carry exact failing cases between frozen Geometry candidates.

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
