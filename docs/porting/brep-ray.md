# B-rep ray firing

```csharp
using TedToolkit.Geometry;

var box = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 10);
var result = box.RayFire(new(-5, 5, 5), new(1, 0, 0));
if (result.Hit is { } hit && result.Region is { } region)
    Console.WriteLine($"{hit.Kind} at {hit.Point}, exterior origin: {box.GetRegion(region).IsExterior}");
```

`Brep.RayFire` normalizes the direction so the search limit and hit
distance use model units. The result identifies the first entity in the
snapshot. Nearby hits prefer vertices over edges and edges over faces.
The search includes face trims and holes, model-space edges, and vertices.
For a face hit it uses the oriented side facing the origin and drops a
nearby point onto the surface for a tangent approach. For an edge hit
it selects the sector around the edge tangent. For a vertex hit the
incident sectors vote for the origin region.

A miss reports the exterior region, including a ray whose distance
limit stops it before the first hit. A contact at the origin to
numerical precision sets `StartsOnBoundary` and returns no hit or region.
If the local sector cannot be determined, the contact is available with
a null region. Face-sector recovery takes a fixed local step of
`1e-4` model units because managed snapshots carry no body tolerance.

The native edge sector routine also resolves coincident higher-order
curve directions. The managed edge query uses the ray direction and
the incident face frames. The [point classification comparisons](brep-point-classification.md)
verify coincident straight edges, radial boundary ties on boxes, and a
wire attached to a box. Curve step-off in higher-order coincidences
and general nonmanifold radial ordering remain open. B-rep snapshots
have no shell-vertex incidence for the native isolated shell-vertex branch.
