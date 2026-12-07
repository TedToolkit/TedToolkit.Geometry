# B-rep boundary stitching

`BrepStitcher.IntoShell` joins coincident boundary vertices and edges within
a model-space distance. It assembles a consistent set of oriented face
sides and supports open sheets. A sheet assembly remains two-sided even
when its joined edges form a closed envelope. `BrepStitcher.IntoSolid`
assembles material regions when the corresponding faces close. It starts at
one tenth of the specified model tolerance and searches up to one two-hundredth
of the model bounding-box diagonal.

```csharp
using TedToolkit.Geometry;

var first = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 2, 2);
var second = BrepPrimitives.CreatePlanarRectangle(
    Frame3d.Identity.Translate(new(2.002, 0, 0)), 2, 2);
var stitched = BrepStitcher.IntoShell([first, second], maximumGap: 0.01);
```

Both operations accept an existing B-rep or several snapshots to assemble.
They return a `BrepStitchResult` with the resulting body, its solid status,
the joined edge-pair count, and separate maximum vertex and sampled curved
edge gaps. A straight pair's separation contributes through the vertex
diagnostic, following the native fast comparison. The result selects a
representative edge and retains each face's supporting surface. Its UV trim
continues to follow the corresponding parameter on that face. An accepted
gap can therefore remain between a trim's model-space trace and the shared
edge.

Shell sewing can split edges at existing boundary vertices and collapse short
open boundary edges in face loops. A collapsed edge keeps its short UV span
as a trim associated with the surviving vertex. Solid assembly propagates
orientation across shared edges and uses the enclosed volume sign for the
outward orientation. Independently sewn inner envelopes can bound another
material region inside the enclosing solid. Existing material boundaries
and adjacent cavity flags are carried forward.
