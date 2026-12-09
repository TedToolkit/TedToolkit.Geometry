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
compares the B-rep's topology, area, and volume against analytic values and both
captured implementations. The mesh comparison checks edge incidence and winding,
Euler characteristic, area, and signed volume. The meshes use independent sample
layouts. B-rep measurements use a relative comparison tolerance of `4e-6`
and tessellated measurements use `0.005`.

The fixed SolidCore primitive call returns a linear-solve failure for the full
turn. The Rust probe records that outcome and extrudes an annulus of the same
dimensions through the pinned kernel. It then runs SolidCore's B-rep
measurement, record conversion, and welded tessellation on that body.

## Regenerate

Initialize SolidCraft and prepare the historical SolidCore reference. Use the Rust version in `solidcore-pin.json`.

```sh
git submodule update --init -- externals/solidcraft
dotnet run --project build/Geometry.Reference -c Release -- prepare-legacy
dotnet run --project build/Geometry.Reference -c Release -- legacy --output .reference/hollow_cylinder.solidcore.json
TEDTOOLKIT_HOLLOW_CYLINDER_SOLIDCORE_REFERENCE="$PWD/.reference/hollow_cylinder.solidcore.json" \
  dotnet run --project tests/TedToolkit.Geometry.Tests -c Release -- --treenode-filter '/*/*/HollowCylinderTests/*'
```

In PowerShell, set the environment variable before running the test.

[SolidCore conversion](https://github.com/tangency-labs/solidcore/tree/3a3183ea2553b5744f9a55b0b7fcf1de640c7f7a/crates/solidcore-convert/src/brep)
· [SolidCore shared-edge meshing](https://github.com/tangency-labs/solidcore/blob/3a3183ea2553b5744f9a55b0b7fcf1de640c7f7a/crates/solidcore-tess/src/mesher/mod.rs)
· [Pinned Rust capture](../../tests/Reference/hollow_cylinder.solidcore.json)
