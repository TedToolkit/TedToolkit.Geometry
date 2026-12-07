# Body surface area and volume

```csharp
using TedToolkit.Geometry;

var box = BrepPrimitives.CreateBox(Frame3d.Identity, 2, 3, 4);
var area = box.GetSurfaceArea();
var volume = box.GetVolume(relativeTolerance: 1e-6);
```

`GetSurfaceArea` sums each topological face once. An open sheet
contributes its geometric area, and a shared material interface
contributes once. A body with zero faces has zero area.

`GetVolume` sums the outward surface flux of `(z - center.Z)`
on the boundary of the material regions. It uses the same
trimmed-face integrator as the area queries. Opposite uses of a
face shared by two material regions cancel. A void's wall
subtracts volume because its material-side outward direction
points into the void. [Entity mass attributes](brep-mass-attributes.md)
can supply effective thickness or radii for sheets, wire edges,
and isolated vertices.

The volume calculation centers and scales the flux over the
support bounds of the contributing faces. A distant standalone
vertex or wire therefore leaves the integration frame unchanged.
The relative tolerance controls the adaptive integration.
Areas are in square model units and volumes are in cubic model units.

## Native mapping and verification

| Native entry point | Managed API | TUnit comparison |
| --- | --- | --- |
| `SmApiBrepComputeArea` | `Brep.GetSurfaceArea` | `Should_measure_every_face_once_for_surface_area` |
| `SmApiBrepComputeVolume` | `Brep.GetVolume` | `Should_measure_enclosed_material_volume_and_subtract_voids` |

The cavity comparison uses an explicit material-to-void boundary
in the managed fixture and a Boolean difference in the native
fixture. The shared interface comparison uses a selected-face
linear sweep in both kernels. The same TUnit comparisons also replay
the [entity mass attribute fixture](brep-mass-attributes.md).

```sh
  dotnet run --project tests/TedToolkit.Geometry.Tests/TedToolkit.Geometry.Tests.csproj -c Release -- --treenode-filter '/*/*/BrepBodyMeasuresTests/*'
```

In PowerShell, set `TEDTOOLKIT_BREP_BODY_MEASURES_REFERENCE` to the
absolute snapshot path before running TUnit.
