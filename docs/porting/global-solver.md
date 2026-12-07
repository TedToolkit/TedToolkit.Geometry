# Global solver traversal

| Native operation | Managed API |
| --- | --- |
| `SolveIt`, `SolveBranch`, `Subdivide` | `Traverse`, with options and an objective bound scoped to each call |
| `AreReadyForLocalSolve` | `IsReadyForLocalSolve` and `IsBezierSurface` |
| `sm_FindLargestNonLeaf`, `FindBestSubdivisionNode` | `SelectSubdivision` |
| `BranchMayContainAnswers` | Default pruning for box overlap, Euclidean distance, parallel and rotational projection, perspective projection, planar directed distance, signed pivot distance, ray intersection, and signed 3D directed distance |
| Base `LocalSolve`, `SM_ST_NODES_ONLY` | `FindCandidateBranches` collects node tuples in visit order |
| `LocalSolve` overrides and `SetBestAnswerSoFarSq` | The callback and its `GlobalLocalSolveResult` request subdivision or update the running bound |

## Traversal

The search checks the current tuple before attempting a local solve or
subdivision. Its default readiness rule accepts a tuple when every node is
a leaf or a Bézier surface node whose first child is auxiliary data.
Subdivision replaces one node in the tuple. The eligible node with the
largest squared spatial diagonal wins, with ties resolved in favor of the
later tree. The default is depth-first with the first child first. Minimization
prefers the nearer child center and maximization prefers the farther child
center. Ray and signed 3D directed minimization compare the projected line
parameters instead.

With no geometry-specific local callback, each eligible tuple becomes a
candidate. The callback can request further subdivision of the current
tuple or supply a new objective bound, which applies immediately to
subsequent branches. The managed API returns an empty result when any input
hierarchy is empty. The native traversal assumes non-null root nodes.
One-tree searches pass the default rejection check. Intersection checks
all pairs in a three-tree tuple.

## Pinned pruning behavior

The distance test follows the native asymmetric tolerance comparisons.
When the farthest distance is below the target, it subtracts the tolerance
before comparing. When the nearest distance is above the target, it adds
the tolerance. This behavior is covered by exact-target and rejected cases.
The planar directed test uses its fixed `1e-6` margin on squared
perpendicular separation. The pinned SolidCore perspective test samples
each bounding sphere using its own center and radius. For projected extrema
the objective is the length of the double cross product with the plane
normal. Projection bounds multiply by the normal's squared length before
applying the objective tolerance.
The default starting bound is the native `1e20` sentinel. Euclidean
maximization and planar directed maximization convert that sentinel to zero.

The [solver result accumulator](solver-solutions.md) ports
`AddSortedSolution` and `IdenticalSolutions`. Duplicate maximum candidates
retain the larger objective in Euclidean, planar directed, and projected
maximum searches. Exact ties retain the existing witness. The curve-on-surface
projection uses the trace and its surface partial derivatives. The
managed constant-normal path delegates to the projected spline solver
for an affine lift or a straight ruling on a certified cylinder or cone.
For varying normals the curve-on-surface search bounds its tangential
equations over each span pair. General geometry-specific solver dispatch remains in the
porting plan. The
`my_test_cci_tangent` regression exercises curve intersections and belongs
with that operation in Batch 06.

## SolidCore comparison

[Spatial search tests](../../tests/TedToolkit.Geometry.Tests/GlobalSpatialSearchParityTests.cs)
compare subdivision order, projection decisions, and duplicate maximum
selection with [the pinned Rust fixture](../../tests/Reference/spatial_search.solidcore.json).
