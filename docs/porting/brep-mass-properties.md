# Mass properties

```csharp
using TedToolkit.Geometry;

var solid = BrepPrimitives.CreateBox(Frame3d.Identity, 2, 3, 4);
var origin = new Point3d(1, 1.5, 2);
var found = solid.TryGetMassProperties(3, origin, out var properties);
```

`TryGetMassProperties` returns the material boundary area, enclosed
volume, mass, world-space centroid, and inertia about the requested
origin. Density is uniform and measured in mass per cubic model unit.
It must be finite and at least `1e-12`. The method returns false
when the body fails the closed-manifold test, carries an
[entity mass attribute](brep-mass-attributes.md), or has volume or
mass below `1e-12`.

Moments use the X, Y, and Z axes through the reference point,
parallel to the world axes. Products use the native YZ, ZX, and XY
order and represent the signed integrals of those coordinate
products. For the box above the mass is 72 and the moments are
`(150, 120, 78)` in mass times square model units.

The trimmed surface integrator accumulates area, volume, and first
and second moments together. It evaluates the volume moments using
the antiderivatives of the coordinate monomials in Z. Integration
is centered on the material boundary's control bounds. A
parallel-axis shift applies the requested origin after integration.
The shift keeps products in a scaled form until their final
conversion to double, so a large intermediate square can still
yield a finite result.

## Native mapping and verification

| Native entry point | Managed API | TUnit comparison |
| --- | --- | --- |
| `SmApiBrepComputeMassProperties` | `Brep.TryGetMassProperties` | `Should_measure_uniform_mass_properties_about_the_requested_origin` |

The comparison exercises the native rejection of an attributed
face and also replays the face, edge, and vertex cases in the
[mass attribute fixture](brep-mass-attributes.md). The isolated-vertex
case verifies the closed-manifold gate in the managed topology.

```sh
  dotnet run --project tests/TedToolkit.Geometry.Tests/TedToolkit.Geometry.Tests.csproj -c Release -- --treenode-filter '/*/*/BrepBodyMeasuresTests/Should_measure_uniform_mass_properties_about_the_requested_origin'
```

In PowerShell, set `TEDTOOLKIT_BREP_MASS_PROPERTIES_REFERENCE` to the
absolute snapshot path before running TUnit.
