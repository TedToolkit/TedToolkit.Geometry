# Selected-face stitching

`BrepStitcher.StitchFace` imprints and sews a selected B-rep face against
receiving topology in the same snapshot. The multi-snapshot overload
numbers the faces in input order.

```csharp
using TedToolkit.Geometry;

var panel = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 2, 2);
var neighbor = BrepPrimitives.CreatePlanarRectangle(
    Frame3d.Identity.Translate(new(2, 0, 0)), 2, 1);
var result = BrepStitcher.StitchFace([panel, neighbor], new BrepFaceId(1), tolerance: 5e-6);
```

The operation uses the selected face's edges and vertices to match
receiving geometry. It splits a receiving boundary when only part of it
matches. A transverse intersection inserts the common trace on both
faces, including a slit when the entire trace lies inside one face.
Coplanar overlap splits the footprints into cells, keeps one face for
each shared cell, and retains the surrounding boundaries. The input
snapshots remain usable after sewing.

The supplied approximation tolerance is in model units. The pinned
merge paths use four times this value for vertex and split candidates
and eight times this value for matching edges. The receiving vertex
represents a close match. For larger accepted gaps, the shared vertex
uses the midpoint while existing supporting surfaces and trimming
curves retain their geometry. The result reports joined edges and
measured gaps.

The current implementation imprints straight boundaries on affine
planar support charts. It also sews existing curved rims when a
one-sided surface control hull meets a planar support on a matched
natural boundary. General curved imprints, isolated interior contacts,
and partitioning material regions through solid intersections remain open.
