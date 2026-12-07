# B-rep entity mass attributes

```csharp
using TedToolkit.Geometry;

var sheet = BrepPrimitives.CreatePlanarCircle(Frame3d.Identity, radius: 2);
var face = new BrepFaceId(0);
var thickSheet = sheet.WithFaceMassAttribute(face, new BrepFaceMassAttribute(3, 0.25));
var volume = thickSheet.GetVolume(); // π cubic model units
var cleared = thickSheet.WithFaceMassAttribute(face, null);
```

`WithFaceMassAttribute`, `WithEdgeMassAttribute`, and `WithVertexMassAttribute`
return an immutable snapshot with the same topology IDs. Each entity exposes
its optional `MassAttribute`. Passing null clears the attribute. The typed
values store the native density and dimension components, and accept finite
signed values. The native third vector component is unused by these queries.

`GetVolume` adds these contributions to the enclosed material volume.

| Entity | Effective volume |
| --- | --- |
| Face with both sides in the same region | For thickness greater than `1e-12`, integrate the mean area of the two surfaces offset by half the thickness in opposite directions, then multiply by the thickness. |
| Wire edge | The spatial length of the trimmed edge times π and the square of the radius. |
| Isolated vertex | `4π/3` times the signed cube of the radius. |

Faces separating regions, edges incident to faces, and vertices attached
to edges or singular trims are excluded from the effective volume calculation.
The geometric surface area query still integrates each original trimmed face.
The uniform-density `TryGetMassProperties` query returns false if any face,
edge, or vertex carries the attribute. Density is stored for use by
per-entity property calculations.

## Native mapping and verification

| Native source | Managed entry point |
| --- | --- |
| `SM_AI_MASS_PROPERTIES`, `SmAObject::AddAttribute`, `SmAObject::RemoveAttribute` | Typed mass attributes, `With*MassAttribute`, and each entity's `MassAttribute` property |
| `SmBrep::ComputePreciseProperties`, `SmFace::ComputePreciseProperties`, `SmEdge::ComputePreciseProperties`, and `SmVertex::ComputePreciseProperties` | Volume contributions from `Brep.GetVolume` |
| `SmApiBrepComputeArea` and `SmApiBrepComputeMassProperties` | `Brep.GetSurfaceArea` and `Brep.TryGetMassProperties` |

The native capture
contains 45 observations across 15 fixtures. The existing TUnit comparisons
for area, volume, and uniform mass properties replay the corresponding
observations. Cases cover adding and removing attributes, planar and curved
sheets, material walls, attached vertices, and wire and isolated components with
signed radii. The doubly curved trimmed patch also compares an independent
curvature integral. The apex of the uncapped cone reports native offset
integration failure and produces `ArithmeticException` in the managed query.

```sh
  dotnet run --project tests/TedToolkit.Geometry.Tests/TedToolkit.Geometry.Tests.csproj -c Release -- --treenode-filter '/*/*/BrepBodyMeasuresTests/*'
```

In PowerShell, set `TEDTOOLKIT_BREP_MASS_ATTRIBUTES_REFERENCE` to the absolute
snapshot path before running TUnit.
