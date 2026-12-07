# B-rep face-pair stitching

`BrepStitcher.StitchFacePairs` matches the boundary of each retained face
to its designated counterpart. Face IDs come from the input snapshot. For
an assembly supplied as several snapshots, face IDs index their concatenated
face arrays in input order.

```csharp
using TedToolkit.Geometry;

static BrepFacePairStitchResult ReplaceFace(Brep body, BrepFaceId replacement, BrepFaceId original)
{
    return BrepStitcher.StitchFacePairs(body, [new(replacement, original)],
        tolerance: 1e-5, removePairedFaces: true);
}
```

Each pair checks vertex counts, vertex separations, and edges bounded by
matched vertices. Curved edges use directed, sampled point drops to measure
the gap. Reversing an edge's parameter direction and rotating the start of
a loop are supported. The diagnostics are model-space distances. The
explicit tolerance applies throughout the managed operation. The native
routine also incorporates body and topology-entity tolerances.

All face pairs must pass before topology changes. By default both faces
are retained and eligible lamina vertices can join. With
`removePairedFaces: true`, the counterpart faces are removed first.
Removing a face can open a material region into an adjacent void. The
vertex with more incident edges supplies the shared coordinate, with the
retained face's vertex taking precedence on ties. Edges keep their spatial
curves and UV trims. Edge joins are zero in USD BRep v1.0.2 because the
checked edge pairs are never added to the native join loop's input.
Managed edits produce a new snapshot. If a pair fails, the result carries
the input snapshot and the gaps measured before rejection.
