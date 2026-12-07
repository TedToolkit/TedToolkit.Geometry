# Face and body bounds

```csharp
using TedToolkit.Geometry;

var box = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 7, 4);
var faceBounds = box.GetFaceBounds(new BrepFaceId(0));
var bodyBounds = box.GetBounds(BrepBoundsMode.Tight);
```

`GetFaceBounds` returns a world-axis-aligned box for the selected
face. The loose path pads the vertex and edge enclosures when
either surface parameter direction is linear. For other faces it
pads the full support control net, including its untrimmed parts.

The tight path starts at the spatial boundary. For a curved
surface it searches the signed maxima along the six world-axis
directions in a UV rectangle covering the trims. The box accepts
the maxima that belong to the face. A hole can exclude a support
witness and its boundary still contributes through the edge bounds.

`GetBounds` unions all vertices, edges and faces, including wires
and isolated vertices. In loose mode each entity box receives
padding when it joins the union. A face contributes its
face-level padding and an additional union padding. In tight mode
the body refines entity boxes extending beyond the accumulated
enclosure. An empty body returns `Bounds3d.Empty`.

Both queries take `modelTolerance`, which defaults to `1e-5` model units. It
controls padding in the loose path and trim proximity in the tight path.

For a face with point loops and no spatial edges, the tight query encloses
its modeled support control net and the loop vertices. The fallback can be
wider than the actual surface extrema. The tight face query also throws
`ArithmeticException` when a face vertex or an edge or surface enclosure
crosses SolidCore's `1e150` coordinate threshold. This check runs before
the extrema search.

The [pinned Rust capture](../../tests/Reference/face_bounds_without_edges.solidcore.json)
exercises a flat face and a bulged patch with a lone vertex loop, two
oversized spline controls of opposite signs, and an oversized vertex.
TUnit compares both corners of the fallback enclosures and the refusal
outcomes. It checks sampled containment and the contribution to the body
enclosure separately.

## Native mapping and verification

| Native entry point | Managed API | TUnit comparison |
| --- | --- | --- |
| `SmApiFaceBoundingBox` | `Brep.GetFaceBounds` | `Should_bound_faces_using_their_trims_and_model_tolerance` |
| `SmApiBrepBoundingBox` | `Brep.GetBounds` | `Should_union_body_bounds_including_wires_and_isolated_vertices` |

The face comparison includes the holed-box fixture from
`TestSmIntersectors.cpp` and the four independent cap choices from
`TestSmSweepAlongPlanarPath`. The body comparison includes the
rotated box from `TestSmMassProperties`, the null status from
`TestSmInvalidInputCodes`, and the repeated-sweep bound from
`TestSmCreateLinearSweepOblique`. Managed face IDs map the native
null-face case to an invalid ID. The body query uses a managed
instance receiver.

```sh
  dotnet run --project tests/TedToolkit.Geometry.Tests/TedToolkit.Geometry.Tests.csproj -c Release -- --treenode-filter '/*/*/BrepBoundsTests/*'
```

In PowerShell, set `TEDTOOLKIT_BREP_BOUNDS_REFERENCE` to the absolute
snapshot path before running TUnit.
