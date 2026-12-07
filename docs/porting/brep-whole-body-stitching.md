# Whole-body stitching and orientation

`BrepStitcher.StitchAndOrient` sews the eligible boundaries of one or more
B-rep snapshots and adjusts the face charts. The input snapshots remain
usable after the operation.

```csharp
using TedToolkit.Geometry;

var first = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 2, 2);
var second = BrepPrimitives.CreatePlanarRectangle(
    Frame3d.Identity.Translate(new(2.0002, 0, 0)), 2, 2);
var sewn = BrepStitcher.StitchAndOrient([first, second], modelTolerance: 1e-5);
```

The first pass uses twice the body tolerance, capped at `0.001` model units.
If at least two lamina edges remain, a second pass uses twenty times
the first tolerance. The default body tolerance of `1e-5` gives passes at
`2e-5` and `4e-4`. Each pass can collapse short edges, split edges near
vertices and remove laminar slivers. The vertex pair, edge pair and
vertex-to-edge checks use the larger of the pass distance and the sum of
the two entities' stored tolerances. Split searches first use the edge's
bounding box with the pass distance, then test the projection against
the local distance and check its clearance from both endpoints.

When two eligible vertices share an edge, the stitch compares that edge's
sampled length with twice the endpoint gap. A short lamina edge can collapse
when squeezing is enabled. Long curves can keep their geometry and acquire
a shared endpoint. When at least four lamina edges coincide, the inward
directions of their faces determine the order around the edge. Sewing
skips a pair whose faces would separate other coincident faces onto both
sides of the pair's angular interval.

Joining curved edges preserves the correspondence between each face's UV
trim and the shared spatial edge. The face support stays in place, so a gap
accepted during sewing can still separate a trim from the representative edge.

When lamina edges remain, normal orientation uses the component's
oriented face adjacency. For a closed assembly, the charts on the
exterior solid boundary face outward. The pinned routine also swaps
charts between two distinct bounded regions in the closed path.

## Closure reports

`BrepStitcher.StitchAndOrientWithReport` returns the sewn snapshot and its
vertex merges, edge merges, short edge collapses and edge splits in edit
order. Call `BrepOperations.StitchAndOrientWithReport` for a portable
`BrepRecord`. Each entry includes a certified pre-edit gap bound and the
stored tolerance before and immediately after the edit. The reported
growth rounds the positive difference outward. A curved edge merge can
also raise the tolerance of its endpoint vertices.

An edge merge uses a continuous correspondence over both complete edge
intervals. A short edge collapse encloses the entire removed edge around
the kept vertex. A split reports the gap from the reused vertex to its
projected parameter on the original edge and includes the tolerance
increase of that vertex. SolidCore creates a vertex on the edge and
joins it to its neighbour in a separate edit.

An entry's IDs refer to the working topology at the indicated sewing
pass. Later edits and compaction can remove or remap those IDs. If a gap
cannot be enclosed, the reported operation throws and leaves the input
snapshots intact.

## Sweeping a profile with a shared vertex

A boundary can visit a point twice when a hole meets its outer loop at
one vertex. `CreateLinearSweep` gives each visit its own edge along the
sweep while keeping the common vertex at each station. For the end cap,
a hole with one shared vertex is spliced into the outer loop. The
[WR-591 comparisons](../../tests/TedToolkit.Geometry.Tests/BrepPrimitivesTests/StitchAndOrientWithReportTests.BoundaryPairs.cs)
cover every rotation of the profile and both loop reversals.

## Orienting faces before sewing

`BrepStitcher.OrientTrimmedSurfaces` accepts one snapshot or a collection
of snapshots. When both sides of a face share a region, the operation
samples a UV trim and clips an isocurve into the face to find an interior
point. It counts distinct [trimmed-face contacts](curve-brep-intersections.md)
in both directions from that point. A valid pair has an odd count on one
side and an even count on the other after removing the origin contact.
The native sample order and a maximum of two valid pairs determine the
component's reference side. A face-side majority selects the UV
transpositions, with the reference side breaking a tie.

`normalsOutward` selects the reference direction for geometric voting.
`unifyOnly` uses adjacency alone. A face listed in `preferredUvSwaps`
is transposed before voting when it starts a component. A listed face
reached through adjacency contributes its preference to the component
vote. Transposition updates the support and UV trims while shell uses
continue to denote their physical sides.

The result reports `MaybeNotClosedSolid` if the ray pairs disagree,
provide a tied vote, or leave ambiguous face-side adjacency. The managed
query treats a ray lying along another face as inconclusive. When walking
both sides of a face remains possible after the native angle threshold,
the managed result flags the component and retains its charts.
Nonmanifold radial pairing and the angle-limited retry lack dedicated
native fixtures.

## Native mapping and verification

| Native entry points | Managed API | Evidence |
| --- | --- | --- |
| `stitch_and_orient_reported`, `ClosedGap` | `BrepStitcher.StitchAndOrientWithReport` | [Pinned SolidCore fixture](../../tests/Reference/stitch_closure_report.solidcore.json) and [TUnit report tests](../../tests/TedToolkit.Geometry.Tests/BrepPrimitivesTests/StitchAndOrientWithReportTests.cs) |
| `SmApiStitch(SmBrep*)`, `SmBrep::StitchAndOrient`, `StitchFaces` | `BrepStitcher.StitchAndOrient` | One TUnit comparison against the pinned body source probe, including the null-input case in `TestSmErrorCodes` |
| `SmBrep::OrientTrimmedSurfaces`, `SmFaceuse::CollectAdjacentFaceuses` | `BrepStitcher.OrientTrimmedSurfaces` | Seven orientation cases in the same TUnit comparison |

The probe measures the output status, oriented topology, chart normals,
and closed-body volume for open panels, planar and curved closures,
separate and nested shells, and bodies that were sewn before orientation.
It also covers shorter boundary segments, residual gaps, and sliver and
short-edge cleanup. Direct orientation of a one-seam box assembly
checks outward, inward and adjacency-only modes and UV swap preferences
on the seed and its neighbor. An open sheet checks the diagnostic and a
curved closure checks the trimmed isocurve path.

```sh
  dotnet run --project tests/TedToolkit.Geometry.Tests/TedToolkit.Geometry.Tests.csproj -c Release -- --treenode-filter '/*/*/BrepStitcherTests/Should_stitch_and_orient_the_whole_body'
```

In PowerShell, set the same environment variable to the absolute snapshot
path before running TUnit.
