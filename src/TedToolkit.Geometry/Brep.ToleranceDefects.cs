// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts heal_short_edges_and_slivers in heal/tolerance_defects.rs.

namespace TedToolkit.Geometry;

/// <summary>Records the candidate edits and the tolerance defects that could not be repaired.</summary>
/// <param name="SpanCuts">Certified removals of near-point spline spans, grouped by edge.</param>
/// <param name="EdgeCollapses">Certified short-edge contractions in application order.</param>
/// <param name="FaceCollapses">Certified two-edge face collapses in application order.</param>
/// <param name="SpanRefusals">Uncertified spline span cuts on surviving edges.</param>
/// <param name="EdgeRefusals">The last contraction refusal for each surviving candidate edge.</param>
/// <param name="FaceRefusals">Two-edge faces that remained candidates in the final pass.</param>
/// <remarks>All entity IDs refer to the input snapshot, including when an earlier edit renumbered the candidate.</remarks>
public sealed record BrepToleranceDefectEdits(IReadOnlyList<BrepDegenerateSpanCut> SpanCuts,
    IReadOnlyList<BrepShortEdgeCollapse> EdgeCollapses, IReadOnlyList<BrepTwoEdgeFaceCollapse> FaceCollapses,
    IReadOnlyList<BrepDegenerateSpanRefusal> SpanRefusals, IReadOnlyList<BrepShortEdgeRefusal> EdgeRefusals,
    IReadOnlyList<BrepTwoEdgeFaceRefusal> FaceRefusals)
{
    /// <summary>Gets whether at least one candidate edit passed its local geometric certificate.</summary>
    public bool HasChanges => SpanCuts.Count != 0 || EdgeCollapses.Count != 0 || FaceCollapses.Count != 0;

    /// <summary>Gets the number of neighboring edge re-ends, including repeated re-ends of the same edge.</summary>
    public int ReendedEdgeCount => EdgeCollapses.Sum(collapse => collapse.ReendedEdges.Count);

    /// <summary>Gets the largest certified displacement of removed geometry in model units, or zero for no edits.</summary>
    public double LargestBound => SpanCuts.Select(cut => cut.MovementBound)
        .Concat(EdgeCollapses.Select(collapse => collapse.EdgeDistanceBound))
        .Concat(FaceCollapses.Select(collapse => collapse.CoincidenceBound)).DefaultIfEmpty().Max();
}

/// <summary>Represents a kernel candidate before the full body validation gate in Ops.</summary>
/// <param name="Body">The candidate snapshot, or the input snapshot if no edits were certified.</param>
/// <param name="Edits">The certificates and refusals referring to the input snapshot.</param>
/// <param name="FaceSources">For each candidate face in order, the corresponding input face.</param>
public sealed record BrepToleranceDefectCandidate(Brep Body, BrepToleranceDefectEdits Edits, IReadOnlyList<BrepFaceId> FaceSources);

public sealed partial class Brep
{
    /// <summary>Builds a candidate that repairs certified tolerance-scale defects on this body.</summary>
    /// <param name="cancellationToken">Cancels candidate construction.</param>
    /// <returns>The candidate, its input face identities, and its edit report.</returns>
    /// <remarks>Cuts near-point spline spans first. It then alternates short-edge contraction and
    /// two-edge face removal until neither changes the body. Vertex cluster targets are fixed before
    /// the first contraction. Each surviving edge and vertex retains its input tolerance.</remarks>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public BrepToleranceDefectCandidate CreateToleranceDefectRepair(CancellationToken cancellationToken = default)
    {
        var spans = CutDegenerateEdgeSpans(cancellationToken);
        var body = spans.Body;
        var targets = body.FindShortEdgeTargets(cancellationToken);
        var order = new ToleranceRepairOrder(body);
        var edges = new List<BrepShortEdgeCollapse>();
        var faces = new List<BrepTwoEdgeFaceCollapse>();
        var edgeRefusals = new SortedDictionary<int, BrepShortEdgeRefusal>();
        var faceRefusals = new SortedDictionary<int, BrepTwoEdgeFaceRefusal>();
        // Each round that schedules another round removes at least one face.
        while (true)
        {
            var contracted = body.CollapseShortEdges(order, targets, edges, edgeRefusals, cancellationToken);
            body = contracted.CollapseTwoEdgeFacesPass(order, faces, faceRefusals, cancellationToken);
            if (ReferenceEquals(body, contracted))
                break;
        }
        var liveEdges = order.Edges.ToHashSet();
        var edits = new BrepToleranceDefectEdits(spans.Cuts, edges.AsReadOnly(), faces.AsReadOnly(),
            Array.AsReadOnly(spans.Refusals.Where(refusal => liveEdges.Contains(refusal.Edge.Index)).ToArray()),
            Array.AsReadOnly(edgeRefusals.Values.Where(refusal => liveEdges.Contains(refusal.Edge.Index)).ToArray()),
            Array.AsReadOnly(faceRefusals.Values.ToArray()));
        return new(body, edits, order.Faces.AsReadOnly());
    }

    private sealed class ToleranceRepairOrder(Brep body)
    {
        public List<int> Edges { get; } = Enumerable.Range(0, body._edges.Length).ToList();
        public List<int> Vertices { get; } = Enumerable.Range(0, body._vertices.Length).ToList();
        public List<BrepFaceId> Faces { get; } = Enumerable.Range(0, body._faces.Length).Select(i => new BrepFaceId(i)).ToList();

        public void Remap(Dictionary<BrepEdgeId, BrepEdgeId> edges, Dictionary<BrepVertexId, BrepVertexId> vertices)
        {
            var keptEdges = new int[edges.Count];
            foreach (var (before, after) in edges)
                keptEdges[after.Index] = Edges[before.Index];
            var keptVertices = new int[vertices.Count];
            foreach (var (before, after) in vertices)
                keptVertices[after.Index] = Vertices[before.Index];
            Edges.Clear();
            Edges.AddRange(keptEdges);
            Vertices.Clear();
            Vertices.AddRange(keptVertices);
        }
    }
}
