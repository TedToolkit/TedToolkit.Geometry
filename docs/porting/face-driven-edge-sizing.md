# Face-driven edge sizing

Set `UseFaceSizing` on `BrepTessellationOptions` to derive a target
edge length from the body and the surfaces it bounds.

```csharp
var options = new BrepTessellationOptions(0.01, Math.PI / 9)
{
    UseFaceSizing = true,
};
var mesh = BrepTessellator.TessellateAll(record, options);
```

Body extent is twice the farthest sampled point from the centroid.
The samples include the B-rep vertices and the quarter, midpoint,
and three-quarter points of every edge. A wire uses one fifth of
that extent as its target length, with the chord tolerance as a floor.

For a curved face, the sampler estimates normal change per unit
distance along both parameters at a 9 by 9 grid over the active
surface. It derives a target from the strongest measured bend, the
chord tolerance, and the facet angle when that angle's sag exceeds
the angle floor. The aspect factor and body-size floor prevent a small
bend radius from uniformly forcing short chords across the whole face.

An edge takes the smallest target of its incident faces. Planar faces
impose no target, including planar spline supports. An explicit
`MaximumEdgeLength` can tighten the result. The supplied chord
tolerance and facet angle retain the managed API's explicit values.

## Local size fields

```csharp
var options = new BrepTessellationOptions(0.01, maximumEdgeLength: 2)
{
    MaximumEdgeLengthAt = point => Math.Abs(point.X - 10) < 3 ? 1 : double.PositiveInfinity,
    MinimumTriangleAngleRadians = 25 * Math.PI / 180,
};
var mesh = BrepTessellator.TessellateAll(record, options);
```

`MaximumEdgeLengthAt` receives a point in model coordinates. A finite
positive value tightens the active side-length target at that point.
Zero, negative, and nonfinite values use the baseline. Without an
explicit maximum, the body extent supplies that baseline. An explicit
maximum continues to apply to managed wire edges. SolidCore uses its
extent-based length for wires.

The function enables interior refinement. The sampler applies it at the
model-space midpoints of boundary chords and triangle sides, at candidate
seed positions for 3D spacing, and at each pole for its cap radius. A
straight edge starts with the evenly divided baseline samples and then
subdivides each span using the local target. A curved edge combines the
local length check with its chord and turn checks. Adjacent faces share
one sampled sequence. Chords introduced by later shared-edge splits are
checked again against the field before those faces are rebuilt.

Interior sides are refined when their length exceeds 1.5 times the
sampled target. The baseline still determines the initial lattice pitch.
Results around sharp changes in the field depend on the evaluated sites
and midpoints.

| Pinned SolidCore behavior | Managed evidence |
| --- | --- |
| `size.rs::a_cylinder_is_sized_by_its_radius`, `a_tiny_radius_does_not_shrink_the_side_below_the_floor` | Exact cylinder seam samples for chord-controlled, angle-controlled, and body-floor cases. |
| `a_flat_spline_is_planar_and_a_bent_one_is_not`, `a_plane_has_no_size_cap`, and `prepare` | Adjacent spline and planar sheets match edge sample counts and shared sample coordinates. In the twisted case, triangles on both faces use each shared index pair. |
| Edge-augmented extent in `size.rs` | A large closed wire and a short adjacent line keep SolidCore's sample counts after a rigid placement. The two topological vertices are only 0.2 model units apart. |
| `size.rs::local`, `edges.rs::sample_edge_sized`, and `a_size_function_gives_shorter_sides_where_it_asks` | The wired line and rational circular arc match the pinned SolidCore sample positions. The sized box gains facets near its target region and keeps the length threshold, incidence, area and volume. TUnit also checks invalid field values, seed clearance, cap reach and rechecks after shared-edge splits. |

The [Rust probe](../../tests/Reference/SolidCore/src/mesh_sizing.rs) uses
SolidCore's actual planner.

```sh
dotnet run --project build/Geometry.Reference -c Release -- legacy --fixture mesh-sizing --output .reference/mesh_sizing.solidcore.json
TEDTOOLKIT_MESH_SIZING_SOLIDCORE_REFERENCE="$PWD/.reference/mesh_sizing.solidcore.json" \
  dotnet run --project tests/TedToolkit.Geometry.Tests -c Release -- --treenode-filter '/*/*/SurfaceMeshSizingTests/*'
```

The managed path uses its existing spline planarity check.
Face targets control shared edge samples and, when
[`RefineSurfaceInterior`](surface-chart-refinement.md) is enabled,
guide refinement of interior triangle sides.
