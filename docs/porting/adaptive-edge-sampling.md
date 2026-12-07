# Adaptive edge sampling

The `BrepTessellator` overloads accepting `BrepTessellationOptions`
sample each spatial edge once. Each face evaluates its trim at the
same normalized parameters, including when it traverses the edge in
reverse. Triangle boundaries, edge sample arrays, and topological
vertices share the returned mesh indices.

```csharp
var options = new BrepTessellationOptions(
    chordTolerance: 0.01,
    facetAngleRadians: Math.PI / 9,
    maximumEdgeLength: 0.5);
var mesh = BrepTessellator.TessellateAll(record, options);
```

The sampler measures deviation at the quarter points and midpoint of
each span. It estimates turn from the two half chords, splits spans
whose estimated turn exceeds a quarter turn, and starts a closed edge
with four spans. The optional facet angle applies where the sampled deviation
exceeds one thousandth of the chord tolerance. Straight edges divide
evenly when a longest side is supplied. Authored vertex positions
are the emitted endpoints.

`BrepMesh.EdgeSamplingLimits` identifies an edge retained when
subdivision depth, sample count, or floating-point spacing stops
refinement. It includes the largest sampled chord error and the
largest ratio to an active criterion. `ChordTolerance` and
`IsWithinChordTolerance` report whether the sampled chord error fits
the tolerance even if length or turn still exceeds its limit. The managed options take the
caller's limits directly. The [face sizing option](face-driven-edge-sizing.md)
derives additional side limits from body extent and incident faces.
The original wire comparisons supply the native side length explicitly.

| Pinned SolidCore behavior | Managed evidence |
| --- | --- |
| `edges.rs::circle_edges_are_within_tolerance_and_end_on_vertices`, `edges_are_split_to_the_side_length_and_turn` | The STEP half-disk matches the complete native sample sequences for chord and angle criteria. A hollow cylinder checks actual side lengths, circular chord error, exact endpoint indices, and the same sample spans on both incident faces. A tiny closed disk retains four spans below the angular floor. |
| `bisect_at` quarter probes and the sampled parameter contract | An S-shaped cubic wire is split even though its midpoint lies on the endpoint chord. The resulting nodes match SolidCore and independent SMLib evaluations. Two rotated planar charts reuse the same nonuniform sampling and preserve their local Delaunay property. |
| `mesher/tests.rs::an_edge_stopped_at_its_depth_bound_is_named_within_its_tolerance` | A first-degree spline with the upstream corner at one third matches SolidCore's sample count, depth diagnosis, deviation, and turn excess. Straight edges exercise the sample count and coordinate resolution diagnostics. |
| `stats.rs::CappedEdge` | [Pinned Rust reports](../../tests/Reference/tessellation_diagnostics.solidcore.json) cover a depth cap with and without excess chord error and a locally sized wire that reaches the sample cap. The managed sampler keeps at most 20,000 nodes including both ends. The pinned Rust local sizing route emits 20,001 for that wire. |

By default nonplanar faces use a four-sided fill for compatible
boundaries. Set `RefineSurfaceInterior` for
[constrained curved-face refinement](surface-chart-refinement.md).
