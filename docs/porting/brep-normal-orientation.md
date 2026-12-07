# B-rep normal orientation

`BrepStitcher.UnifyNormals` keeps the UV orientation of a seed face and
propagates it across adjacent faces. The result provides the updated
snapshot and the face IDs whose charts were flipped.

```csharp
using TedToolkit.Geometry;

var oriented = BrepStitcher.UnifyNormals(body, new BrepFaceId(0),
    samplesPerEdge: 10, tolerance: 1e-5);
```

Shared edges supply their directed boundary uses directly. For unsewn
edges, the traversal samples the interior of the current edge and searches
the boundary index for curves within the spatial tolerance. A candidate
must be hit away from its endpoints, have parallel or antiparallel tangents
within five degrees, and have a compatible inward direction across the
seam. A zero sample count limits propagation to shared edges.

A flipped face exchanges U and V, transposes the trim coordinates, and
reverses the orientation and order of each loop's trims. Each shell keeps
its original physical face side through the accompanying face-use flag
change. Space curves and topology IDs are preserved. Faces outside the
reachable component retain their existing charts.

## Native mapping and verification

| Native source | Managed API | Native test |
| --- | --- | --- |
| `SmApiUnifyNormals`, `SmStitch::UnifyNormals`, `SmEdgeuse::EvaluateBinormal` and `SmFace::SwapUV` | `BrepStitcher.UnifyNormals` | `TestSmUnifyNormals` |

One TUnit method maps to the original closed box case. The pinned runner
also probes an unsewn chain, the opposite seed, shared-edge traversal with
zero samples, the sample count needed to find a short neighbor, a circular
rim, and the distance and angular exclusions. It records chart normals,
flipped face IDs, shell incidence, and oriented edge traces. The managed
test verifies that transposed surfaces and trims continue to evaluate at
the corresponding model-space points.

The C# match uses the directed trim tangent on both faces. The pinned
native path can use the candidate curve's intrinsic tangent to choose a
side. For two adjacent rectangular sheets created by the native rectangle
factory, this leaves an opposite-facing chart in place when the candidate
line runs opposite its upward use. The managed operation flips that chart.
The reference fixture records both the factory-created geometry and
equivalently oriented input curves for this seam.

Propagation chooses the first discovered orientation for each face, as
the pinned route does. Selecting among non-manifold radial sectors and
healing an orientation conflict remain separate topology operations.

```sh
  dotnet run --project tests/TedToolkit.Geometry.Tests -c Release -- --treenode-filter '/*/*/UnifyNormalsTests/*'
```

In PowerShell, set `$env:TEDTOOLKIT_UNIFY_NORMALS_REFERENCE` to the absolute
snapshot path before running TUnit.
