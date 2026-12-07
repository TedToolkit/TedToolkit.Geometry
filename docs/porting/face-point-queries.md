# Trimmed-face point queries

```csharp
using TedToolkit.Geometry;

var disk = BrepPrimitives.CreatePlanarCircle(Frame3d.Identity, 2);
var face = new BrepFaceId(0);
var center = disk.ClassifyFaceUv(face, new Point2d(.5, .5));
var sampled = disk.TryGetFaceInteriorPoint(face, out var interior);
var closest = disk.ClosestPointOnFace(face, new Point3d(3, 4, 2));
```

`ClassifyFaceUv` reports outside, interior, edge, or vertex. Outside
includes holes. Boundary classifications carry the matching topology
ID. Vertex proximity takes precedence over edge proximity. Seams can
match a shared edge and a singular trim can match a pole vertex. The
default boundary tolerance is `1e-5` model units. The classifier
allows a narrow UV band beyond the active support bounds and evaluates
the corresponding outer spline span to test physical proximity. It
uses the first surface partials to map the model tolerance into the
local UV chart for the trim checks.

`TryGetFaceInteriorPoint` returns a position and its support parameters.
It scans twenty constant-V lines, then twenty constant-U lines, at
fractions `i / 21` of the active chart, with `i` from zero to nineteen.
The first interval with an interior midpoint supplies a sample at 45
percent of its span. The method returns false if the scan finds no
strict interior point. The representative depends on the choice of
chart and the order of its axes.

`ClosestPointOnFace` minimizes the 3D distance over the selected face,
its trimming edges, and its vertices. It returns a `BrepClosestPoint`
with the original topology ID and available parameter witness. A
support point within the model tolerance of a trim can qualify for the
minimum. The result for the example is at `(1.2, 1.6, 0)`, on the rim.

`FindFacesAtPoint` returns all faces within an acceptance distance, sorted
by the distance to each support. A projection outside a trim or inside a
hole qualifies only if the original query point is within tolerance of a
spatial boundary. A boundary contact still reports the support projection.
The [pinned Rust cases](../../tests/Reference/face_point_contacts.solidcore.json)
cover two parallel sheets, a hole, edge reach in three dimensions, and
stable ordering at equal distances.

On a wound surface with several equally close parameter copies, the
projection prefers the face's authored parameter rectangle. The
[seam-crossing cylinder cases](../../tests/Reference/wound_face_point_contacts.solidcore.json)
compare the selected turn, the distance and support position on both
sides of the seam, and spatial acceptance at a ruling outside the trim.

## Native mapping and verification

| Native entry point | Managed API | TUnit comparison |
| --- | --- | --- |
| `SmApiFaceClassifyUV` | `Brep.ClassifyFaceUv` | `Should_classify_uv_against_trimmed_faces` |
| `SmApiFaceInternalPoint` | `Brep.TryGetFaceInteriorPoint` | `Should_find_a_strict_interior_face_point` |
| `SmApiFaceClosestPoint` | `Brep.ClosestPointOnFace` | `Should_project_onto_one_trimmed_face` |

The disk and sphere preserve the native chart coordinates. The
holed cap and bore wall use managed sweep fixtures, so their UV
queries are mapped through the common world points. The wall charts
exchange the height and circular profile axes. The interior-point test
verifies the first eligible scan line and sample fraction in the
managed chart, the native sample height in its chart, and strict
interiority and common cylinder radius for both spatial points.

```sh
  dotnet run --project tests/TedToolkit.Geometry.Tests/TedToolkit.Geometry.Tests.csproj -c Release -- --treenode-filter '/*/*/BrepFacePointQueryTests/*'
```

In PowerShell, set `TEDTOOLKIT_FACE_POINT_QUERIES_REFERENCE` to the
absolute snapshot path before running TUnit.
