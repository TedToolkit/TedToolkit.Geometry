# Hollow-cylinder comparison

The fixture has height 4 and inner and outer radii 1.5 and 3.5. It exercises
the existing full-turn cylindrical box with two cylindrical walls and two
annular caps.

```csharp
using TedToolkit.Geometry;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;
using System.Text.Json;

var body = BrepPrimitives.CreateCylindricalBox(Frame3d.Identity, 4, 1.5, 3.5, 0, 360);
var json = JsonSerializer.Serialize(BrepConverter.ToRecord(body));
var record = JsonSerializer.Deserialize<BrepRecord>(json)!;
var measurements = BrepOperations.Measure(record);
var mesh = BrepTessellator.Tessellate(record);
```

The record round trip retains the shared closed shell with opposite region
sides, both annular holes, topology tables, and geometric parameters. Ops
uses the existing kernel area and volume queries. Tess samples each spatial
edge once, fills the four-sided wall UV charts on structured grids, and fills
the planar caps between their two closed rims. The initial tessellator uses a
fixed number of parameter segments on curved edges. Its supported charts are
four-sided layouts with matching opposite sides and planar annuli with paired
closed rims.

The TUnit method `Should_round_trip_measure_and_tessellate_a_hollow_cylinder`
compares the B-rep's topology, area, and volume against analytic values and the
current Rust capture. The mesh comparison checks edge incidence and winding,
Euler characteristic, area, and signed volume. The meshes use independent sample
layouts. B-rep measurements use a relative comparison tolerance of `4e-6`
and tessellated measurements use `0.005`.

At the current pin, SolidCore's full-turn primitive returns `Degenerate` from
the linear solve and records a singular LU pivot of `6.000769315822031e-15`.
The Rust probe records the typed cause chain and uses a separate annulus
extrusion of the same dimensions for B-rep measurement, record conversion, and
welded tessellation. Its three original observation rows match the historical
capture. C# constructs the full-turn body through its primitive entry point
and matches the measured Rust annulus. The direct native and managed primitive
outcomes differ on this fixture.

A separate replay with SolidCraft's `UpstreamFixes::all()` setting returned the
same refusal, topology, volume, and mesh. The annulus area differed from the
default-kernel replay by `2.84e-14`. The default-kernel snapshot retains the
historical probe's option profile. [All-fixes replay](../../.reference/current-pin-baseline/hollow-cylinder.all-fixes.raw.tsv)

## Regenerate

Initialize the pinned SolidCraft submodule. Use the Rust version in `solidcore-pin.json`.

```sh
git submodule update --init -- externals/solidcraft
dotnet run --project build/Geometry.Reference -c Release -- current --fixture hollow-cylinder --output .reference/hollow_cylinder.solidcore.json
TEDTOOLKIT_HOLLOW_CYLINDER_SOLIDCORE_REFERENCE="$PWD/.reference/hollow_cylinder.solidcore.json" \
  dotnet run --project tests/TedToolkit.Geometry.Tests -c Release -- --treenode-filter '/*/*/HollowCylinderTests/*'
```

In PowerShell, set the environment variable before running the test.

[SolidCore conversion](../../externals/solidcraft/solidcore/crates/solidcore-convert/src/brep)
· [SolidCore shared-edge meshing](../../externals/solidcraft/solidcore/crates/solidcore-tess/src/mesher/mod.rs)
· [Pinned Rust capture](../../tests/Reference/hollow_cylinder.solidcore.json)
