# B-rep material census

```csharp
using TedToolkit.Geometry;

var box = BrepPrimitives.CreateBox(Frame3d.Identity, 4, 5, 6);
var (solidCount, voidCount) = box.GetMaterialCensus(); // (1, 0)
```

`GetMaterialCensus` counts the regions already identified by the B-rep's topology.
Each material region adds one to the solid count. Each bounded void region adds
one to the void count. The unbounded exterior belongs to neither count. An outer
solid with a cavity and a second solid inside that cavity yields `(2, 1)`.
A sheet in the exterior region yields `(0, 0)`.

`IsManifoldSolid` also requires at least two regions, manifold edges, and the
absence of isolated vertices. For example, adding an isolated vertex to the
exterior of a solid leaves its material census at `(1, 0)` and makes
`IsManifoldSolid` false.

## Native mapping and verification

| Native entry point | Managed API |
| --- | --- |
| `SmApiBrepMaterialCensus` | `Brep.GetMaterialCensus` |
| `SmApiBrepIsManifoldSolid` | `Brep.IsManifoldSolid` |

One TUnit test, `Should_count_material_regions_and_enclosed_voids`, replays
`TestSmMaterialCensus`. The pinned capture
has the upstream test status, the null-pointer rejection, and six bodies.
The managed test compares integer counts and manifold classifications exactly
and checks each fixture's known material volume. Native Boolean operations
build the hollow, disjoint, and nested fixtures. The managed fixtures compose
the same boxes and assign their boundary shells to the corresponding regions.
The native null-pointer status is recorded because the C# query uses an
instance receiver.

```sh
  dotnet run --project tests/TedToolkit.Geometry.Tests/TedToolkit.Geometry.Tests.csproj -c Release -- --treenode-filter '/*/*/BrepMaterialCensusTests/*'
```

In PowerShell, set `TEDTOOLKIT_BREP_MATERIAL_CENSUS_REFERENCE` to the absolute
snapshot path before running TUnit.
