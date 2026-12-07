# Advanced B-rep stitching

`BrepStitcher.StitchAdvanced` sews one or more B-rep snapshots at one
model-space tolerance. The options can be combined independently.

```csharp
using TedToolkit.Geometry;

var first = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 2, 2);
var second = BrepPrimitives.CreatePlanarRectangle(
    Frame3d.Identity.Translate(new(2.002, 0, 0)), 2, 2);
var stitched = BrepStitcher.StitchAdvanced([first, second], tolerance: 0.01,
    options: new(SqueezeSmallEdges: true, RemoveLaminarSlivers: true));
```

| Option | Default | Effect |
| --- | --- | --- |
| `SqueezeSmallEdges` | `false` | Collapses short open edges and retains their UV span at the surviving vertex. |
| `SplitEdgesAtVertices` | `true` | Splits a boundary edge where it passes within tolerance of an existing vertex in its interior. |
| `ManifoldOnly` | `true` | Restricts candidates to lamina and wire topology. Disabling it allows a seam to gain additional incident faces. |
| `RemoveLaminarSlivers` | `false` | Removes isolated sheet faces whose bounded edge traces are covered by the other edges within half the stitch tolerance. |

The result contains an immutable `Brep`, the number of edge joins, the
remaining number of edges used by one face loop, and the maximum vertex
and curved-edge gaps. Distances use the same units as the input geometry.
For straight edges the vertex diagnostic accounts for the separation.
A curved seam must pass the coincidence check across both bounded traces.
Each face keeps its supporting surface and UV trim, so a tolerated gap
can remain between the representative edge and a trim's model-space trace.

The stitch uses the supplied tolerance for managed geometry and can return
open shells. For closed components it reconstructs enclosing and material
regions. The probes verify a three-face seam and material region handling
when a sheet attaches to either side of an existing solid. General radial
sector reconstruction across interacting closed regions and
intersection-driven stitching remain open.
