// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the local seam cleanup of boolean/merge/p1.rs after a separating contact.

namespace TedToolkit.Geometry;

internal sealed record BrepPlanarContactRestoration(BrepImprintEdits Imprint,
    BrepProvenanceEdit? FaceMerge, BrepProvenanceEdit[] EdgeMerges, int[] UnresolvedFaces, int[] UnresolvedEdges);

public sealed partial class Brep
{
    private static BrepPlanarContactRestoration PreparePlanarContactRestoration(Brep stock, BrepFaceId face, Brep tool,
        double tolerance, CancellationToken cancellationToken)
    {
        var pair = ProtoTopologyManager.IntersectBodyFaces(stock, tool, tolerance, cancellationToken, applyBooleanStripRules: true);
        var imprint = pair.Topology.ImprintFaceSections(pair.First, pair.Edges.AsSpan(), cancellationToken, trackProvenance: true);
        var edits = imprint.Edits!;
        BrepProvenanceEdit? faceMerge = null;
        int[] unresolvedFaces = [];
        // The separating edge is inserted with its first use on the original face.
        // Removing that edge joins the split face back into this first use.
        if (edits.Faces.Count == 1 && edits.Faces[0].Source == face.Index)
            faceMerge = new(BrepProvenanceEditKind.Merge, edits.Faces[0].Target, face.Index);
        else if (edits.Faces.Count > 0)
            unresolvedFaces = edits.Faces.Select(edit => edits.GetFaceSource(edit.Target)).Distinct().ToArray();

        var edgeMerges = new List<BrepProvenanceEdit>();
        var unresolvedEdges = new List<int>();
        foreach (var group in edits.Edges.GroupBy(edit => edits.GetEdgeSource(edit.Target)))
        {
            cancellationToken.ThrowIfCancellationRequested();
            var children = group.Select(edit => edit.Target).Distinct().ToArray();
            if (children.Length == 1 && SameSpanLength(imprint.Body.GetEdge(new(group.Key)), imprint.Body.GetEdge(new(children[0]))))
                edgeMerges.Add(new(BrepProvenanceEditKind.Merge, children[0], group.Key));
            else
                unresolvedEdges.Add(group.Key);
        }
        return new(edits, faceMerge, edgeMerges.ToArray(), unresolvedFaces, unresolvedEdges.ToArray());

        static bool SameSpanLength(BrepEdge a, BrepEdge b)
        {
            var first = a.Curve.ApproximateLength(5, a.Interval);
            var second = b.Curve.ApproximateLength(5, b.Interval);
            var roundoff = 64 * (double.BitIncrement(1) - 1) * Math.Max(first, second);
            // The appended split half is first in the vertex-use walk for this local join.
            return Math.Abs(first - second) <= roundoff;
        }
    }
}

public sealed partial class BrepProvenance
{
    private BrepProvenance AfterRejoinedContact(Brep body, BrepPlanarContactRestoration restoration)
    {
        if (restoration.UnresolvedFaces.Any(_faces.ContainsKey) || restoration.UnresolvedEdges.Any(_edges.ContainsKey))
            throw new NotSupportedException("The native merge order of the restored contact is required.");
        var edges = ApplyEdits(_edges, restoration.Imprint.Edges);
        var faces = MergeAt(ApplyEdits(_faces, restoration.Imprint.Faces), restoration.FaceMerge);
        foreach (var merge in restoration.EdgeMerges)
            edges = MergeAt(edges, merge);
        return new(body,
            Select(faces, Enumerable.Range(0, body.Faces.Length).ToArray()),
            Select(edges, Enumerable.Range(0, body.Edges.Length).ToArray()),
            _vertices);
    }
}
