# Trimmed-face area and centroid

```csharp
using TedToolkit.Geometry;

var sheet = BrepPrimitives.CreatePlanarCircle(Frame3d.Identity, 2);
var face = new BrepFaceId(0);
var area = sheet.GetFaceArea(face, relativeTolerance: 1e-6);
var hasCentroid = sheet.TryGetFaceAreaCentroid(face, out var measures);
```

`GetFaceArea` measures the unsigned surface area in square model
units. `TryGetFaceAreaCentroid` evaluates the area and the spatial
area centroid together. It returns false below `1e-12` square
model units. The centroid is a spatial average and can lie off the
surface or in a hole.

The integrator follows the oriented UV loops. Green's theorem
reduces the surface integral to a boundary integral and an inner
integral along each constant-U line. Holes subtract through their
opposite winding. The area density is the magnitude of the cross
product of the first surface partials. The first moments use
model coordinates translated and scaled about the support's
control box. The area-only path evaluates a single component.

The Cash–Karp integrator operates on smooth parameter spans,
including the contacts of trim curves with the surface knot
lines. Each span is mapped to the unit interval before integration
to retain narrow spans and avoid lost steps near large parameter
origins. An unresolved span raises an arithmetic error.

## Native mapping and verification

| Native entry point | Managed API | TUnit comparison |
| --- | --- | --- |
| `SmApiFaceComputeArea` | `Brep.GetFaceArea` | `Should_integrate_unsigned_area_over_the_trimmed_face` |
| `SmApiFaceComputeCentroid` | `Brep.TryGetFaceAreaCentroid` | `Should_measure_area_and_the_spatial_centroid_of_a_face` |

The original `TestSmFaceAreaTinyTrimSpans` allows an accurate area
or an explicit integration failure. The pinned build reports
failure for both area and centroid on this fixture. The managed
test verifies the analytic area and centroid after densifying and
rescaling the same circular trim.

```sh
  dotnet run --project tests/TedToolkit.Geometry.Tests/TedToolkit.Geometry.Tests.csproj -c Release -- --treenode-filter '/*/*/BrepFaceMeasuresTests/*'
```

In PowerShell, set `TEDTOOLKIT_BREP_FACE_MEASURES_REFERENCE` to the
absolute snapshot path before running TUnit.
