# B-rep point classification

```csharp
using TedToolkit.Geometry;

var box = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 10);
var classification = box.ClassifyPoint(new(0, 0, 5));
if (classification.Boundary is { } hit)
    Console.WriteLine($"{classification.Location} at {hit.Point}");
```

`Brep.ClassifyPoint` searches for a qualifying vertex, then an edge,
then a trimmed face. A boundary result carries the topology ID, the
applicable edge parameter or surface UV, the point on the entity, and
its distance from the query position. The zone tolerance defaults to
`1e-5` model units. Face support contacts also use the supplied body
tolerance, with the zone tolerance applied to trim membership.

With `includeBoundary: false`, the region search starts immediately.
A body with a single region returns that region. Other bodies try
positive and negative X, Y, and Z rays in order and use the first
resolved region. Its ID identifies material, a bounded void, or the
exterior through the region's flags. When no ray resolves a region the
result has `BrepPointLocation.Undetermined`.

An exact boundary point can give different answers in region-only mode.
At a point in the interior of a box face, all six attempts can fail.
Along an edge the reverse ray can reach an endpoint and yield a vertex
sector vote. The coincident-span solver preserves the seed insertion
order from the native curve solver. Managed boxes preserve the original
construction-side and curve traversal information for this calculation.
General nonmanifold sector order and the native step-off search for
curved coincidences still need independent comparisons.

## Native mapping and verification

| Native entry point | Managed API | Evidence |
| --- | --- | --- |
| `SmBrep::Point3DClassify` | `Brep.ClassifyPoint` | One TUnit comparison over 34 pinned native inputs and 84 supporting axis rays |

The cases include exact face, edge and vertex points, lower-dimensional
boundary matches within tolerance, two sides of a nearby face, four
vertical box edges, open sheets, wires, bore seams and walls, and a
bounded toroidal cavity. The comparison verifies region flags and
evaluates boundary witnesses on their original managed entities.
The native cavity is a Boolean difference and the managed cavity
is a closed sweep. Their ray witnesses are compared by region flags
because the face seams can occur at different positions.

```sh
  dotnet run --project tests/TedToolkit.Geometry.Tests/TedToolkit.Geometry.Tests.csproj -c Release -- --treenode-filter '/*/*/BrepPointClassificationTests/*'
```

In PowerShell, set `TEDTOOLKIT_BREP_POINT_CLASSIFICATION_REFERENCE` to the
absolute snapshot path before running TUnit.
