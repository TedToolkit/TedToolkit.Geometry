// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the tolerance pass in topology/brep/validation/assert_valid/brep.rs.

namespace TedToolkit.Geometry;

/// <summary>The tolerance rules to apply to a boundary representation.</summary>
public enum BrepToleranceScope
{
    /// <summary>Applies each entity's individual tolerance limits.</summary>
    Body,
    /// <summary>Allows a gap within both incident tolerances when its ball or tube is proved clear.</summary>
    Stitched,
}

/// <summary>The geometry pair and endpoint of a measured tolerance gap.</summary>
public enum BrepToleranceGapKind
{
    /// <summary>The start vertex and spatial edge endpoint.</summary>
    StartVertexEdge,
    /// <summary>The start vertex and face support.</summary>
    StartVertexFace,
    /// <summary>The end vertex and spatial edge endpoint.</summary>
    EndVertexEdge,
    /// <summary>The end vertex and face support.</summary>
    EndVertexFace,
    /// <summary>The spatial edge and face support.</summary>
    EdgeFace,
}

/// <summary>A measured gap above its applicable tolerance.</summary>
/// <param name="Occurrence">The edge occurrence in the face's natural loop order.</param>
/// <param name="Kind">The pair and endpoint that were measured.</param>
/// <param name="Vertex">The affected vertex for an endpoint gap.</param>
/// <param name="Distance">The gap in model units.</param>
/// <param name="Limit">The individual tolerance limit, before any stitched allowance.</param>
/// <param name="Clearance">The clearance decision if an allowance was considered.</param>
public readonly record struct BrepToleranceGapIssue(BrepEdgeUseReference Occurrence, BrepToleranceGapKind Kind,
    BrepVertexId? Vertex, double Distance, double Limit, BrepClearanceStatus? Clearance);

/// <summary>The measurements and remaining issues from the geometric tolerance pass.</summary>
public sealed class BrepToleranceGapReport
{
    private readonly BrepToleranceGapIssue[] _issues;

    internal BrepToleranceGapReport(BrepToleranceGapIssue[] issues, bool crossedIndividualLimit,
        int unmeasuredGapCount, double maximumVertexEdgeGap, double maximumVertexFaceGap, double maximumEdgeFaceGap)
    {
        _issues = issues;
        CrossedIndividualLimit = crossedIndividualLimit;
        UnmeasuredGapCount = unmeasuredGapCount;
        MaximumVertexEdgeGap = maximumVertexEdgeGap;
        MaximumVertexFaceGap = maximumVertexFaceGap;
        MaximumEdgeFaceGap = maximumEdgeFaceGap;
    }

    /// <summary>Gets the remaining issues in face, loop, and occurrence order.</summary>
    public ReadOnlySpan<BrepToleranceGapIssue> Issues => _issues;

    /// <summary>Gets whether any measured gap exceeded its individual limit before growth or stitched allowance.</summary>
    public bool CrossedIndividualLimit { get; }

    /// <summary>Gets the number of individual gaps that could not be measured or certified within tolerance.</summary>
    public int UnmeasuredGapCount { get; }

    /// <summary>Gets whether all gaps passed this tolerance check through measurement or certification.</summary>
    public bool Passes => _issues.Length == 0 && UnmeasuredGapCount == 0;

    /// <summary>Gets the greatest measured vertex-to-edge distance, or zero when absent.</summary>
    public double MaximumVertexEdgeGap { get; }

    /// <summary>Gets the greatest measured vertex-to-face distance, or zero when absent.</summary>
    public double MaximumVertexFaceGap { get; }

    /// <summary>Gets the greatest measured edge-to-face distance, or zero when absent.</summary>
    public double MaximumEdgeFaceGap { get; }
}

/// <summary>The immutable result of attempting to absorb measured geometric gaps into tolerances.</summary>
/// <param name="Body">The snapshot with updated per-entity tolerances, or the original if none grew.</param>
/// <param name="Report">The measurements and findings recorded during the update.</param>
public sealed record BrepToleranceUpdate(Brep Body, BrepToleranceGapReport Report);

public sealed partial class Brep
{
    private const double EdgeGapModelSizeRatio = 800;

    /// <summary>Measures vertex and edge gaps against their incident geometry tolerances.</summary>
    /// <param name="scope">The individual tolerance rules or the stitched-body rules.</param>
    /// <param name="cancellationToken">Cancels traversal, edge gap sampling, and clearance proofs.</param>
    /// <returns>The measurements and issues for this tolerance pass.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The scope is unsupported.</exception>
    /// <exception cref="OperationCanceledException">The calculation was canceled.</exception>
    public BrepToleranceGapReport CheckToleranceGaps(BrepToleranceScope scope = BrepToleranceScope.Body,
        CancellationToken cancellationToken = default)
    {
        if (scope is not (BrepToleranceScope.Body or BrepToleranceScope.Stitched))
            throw new ArgumentOutOfRangeException(nameof(scope));
        return RunToleranceGapPass(update: false, scope, cancellationToken).Report;
    }

    /// <summary>Grows vertex and edge tolerances to absorb gaps within the body-relative size limits.</summary>
    /// <param name="cancellationToken">Cancels traversal and gap sampling before returning a snapshot.</param>
    /// <returns>The updated snapshot and its tolerance report.</returns>
    /// <remarks>An edge increase also raises its endpoint tolerances where needed. This pass measures geometry in the
    /// existing topology. Use <see cref="GetVertexToleranceIssues"/> for the separate wide-vertex clearance check.</remarks>
    /// <exception cref="OperationCanceledException">The calculation was canceled.</exception>
    public BrepToleranceUpdate UpdateTolerances(CancellationToken cancellationToken = default) =>
        RunToleranceGapPass(update: true, BrepToleranceScope.Body, cancellationToken);

    private BrepToleranceUpdate RunToleranceGapPass(bool update, BrepToleranceScope scope, CancellationToken cancellationToken,
        double exactEntityZone = 0, IReadOnlySet<BrepEdgeId>? edgesToMeasure = null)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var vertices = _vertices;
        var edges = _edges;
        var issues = new List<BrepToleranceGapIssue>();
        var vertexClearance = new Dictionary<BrepVertexId, BrepClearanceStatus>();
        var edgeClearance = new Dictionary<BrepEdgeId, BrepClearanceStatus>();
        var baseLimit = WideVertexToleranceRatio * Tolerance;
        double? edgeGapLimit = null;
        var crossed = false;
        var unmeasured = 0;
        var maximumVertexEdge = 0d;
        var maximumVertexFace = 0d;
        var maximumEdgeFace = 0d;
        for (var i = 0; i < _faces.Length; i++)
        {
            var face = _faces[i];
            for (var j = 0; j < face.Loops.Length; j++)
            {
                var loop = GetLoop(face.Loops[j]);
                for (var k = 0; k < loop.TrimCount; k++)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    var trim = loop.GetTrim(k);
                    if (trim.Edge is not { } edge || edgesToMeasure is not null && !edgesToMeasure.Contains(edge))
                        continue;
                    var occurrence = new BrepEdgeUseReference(new(i), j, k, trim.IsReversed);
                    var start = GetEdgeUseVertexGap(occurrence);
                    var end = GetEdgeUseVertexGap(occurrence, atEnd: true);
                    if (update)
                    {
                        TryGrowEndpoint(start);
                        TryGrowEndpoint(end);
                    }
                    CheckEndpoint(occurrence, edge, start, atEnd: false);
                    CheckEndpoint(occurrence, edge, end, atEnd: true);
                    CheckEdge(occurrence, edge);
                }
            }
        }
        var report = new BrepToleranceGapReport(issues.ToArray(), crossed, unmeasured, maximumVertexEdge,
            maximumVertexFace, maximumEdgeFace);
        var body = ReferenceEquals(vertices, _vertices) && ReferenceEquals(edges, _edges)
            ? this : new(vertices, edges, _loops, _faces, _shells, _regions, _authoredRadialUses, tolerance: Tolerance);
        return new(body, report);

        void TryGrowEndpoint(BrepEdgeUseVertexGap? sample)
        {
            if (sample is not { } gap)
                return;
            var distance = Math.Max(gap.EdgeDistance, gap.FaceFoot?.Distance ?? 0);
            if (distance <= vertices[gap.Vertex.Index].Tolerance / 2)
                return;
            crossed = true;
            var grown = 2 * distance;
            if (grown < MaximumVertexToleranceFactor * baseLimit)
                GrowVertex(gap.Vertex, grown);
        }

        void GrowVertex(BrepVertexId vertex, double tolerance)
        {
            if (tolerance <= vertices[vertex.Index].Tolerance)
                return;
            if (ReferenceEquals(vertices, _vertices))
                vertices = (BrepVertex[])_vertices.Clone();
            vertices[vertex.Index] = vertices[vertex.Index] with { Tolerance = tolerance };
        }

        void CheckEndpoint(BrepEdgeUseReference occurrence, BrepEdgeId edge, BrepEdgeUseVertexGap? sample, bool atEnd)
        {
            if (sample is not { } gap)
            {
                unmeasured += 2;
                return;
            }
            maximumVertexEdge = Math.Max(maximumVertexEdge, gap.EdgeDistance);
            CheckVertexGap(occurrence, gap.Vertex, gap.EdgeDistance, edges[edge.Index].Tolerance,
                atEnd ? BrepToleranceGapKind.EndVertexEdge : BrepToleranceGapKind.StartVertexEdge);
            if (gap.FaceFoot is not { } foot)
            {
                unmeasured++;
                return;
            }
            maximumVertexFace = Math.Max(maximumVertexFace, foot.Distance);
            CheckVertexGap(occurrence, gap.Vertex, foot.Distance, GetFaceGapTolerance(GetFace(occurrence.Face)),
                atEnd ? BrepToleranceGapKind.EndVertexFace : BrepToleranceGapKind.StartVertexFace);
        }

        void CheckVertexGap(BrepEdgeUseReference occurrence, BrepVertexId vertex, double distance, double incidentZone,
            BrepToleranceGapKind kind)
        {
            var zone = ZoneForMeasurement(vertices[vertex.Index].Tolerance);
            if (distance <= zone / 2)
                return;
            crossed = true;
            BrepClearanceStatus? clearance = null;
            if (scope == BrepToleranceScope.Stitched && distance <= zone + incidentZone)
            {
                if (!vertexClearance.TryGetValue(vertex, out var status))
                    vertexClearance[vertex] = status = GetVertexClearance(vertex, cancellationToken).Status;
                if (status == BrepClearanceStatus.Clear)
                    return;
                clearance = status;
            }
            issues.Add(new(occurrence, kind, vertex, distance, zone / 2, clearance));
        }

        void CheckEdge(BrepEdgeUseReference occurrence, BrepEdgeId edge)
        {
            var data = edges[edge.Index];
            var zone = ZoneForMeasurement(data.Tolerance);
            if (!TryGetMaximumEdgeFaceGap(occurrence, out var gap, cancellationToken))
            {
                if (update || !TryCertifyRuledRoundJoinGap(edge, zone, cancellationToken))
                    unmeasured++;
                return;
            }
            var distance = gap.Target.Distance;
            maximumEdgeFace = Math.Max(maximumEdgeFace, distance);
            if (distance <= zone)
                return;
            crossed = true;
            var grown = 2 * distance;
            if (update && grown < baseLimit)
            {
                edgeGapLimit ??= GetBounds(modelTolerance: Tolerance).Size.Length / EdgeGapModelSizeRatio;
                if (distance < edgeGapLimit)
                {
                    if (ReferenceEquals(edges, _edges))
                        edges = (BrepEdge[])_edges.Clone();
                    edges[edge.Index] = data with { Tolerance = grown };
                    if (data.StartVertex is { } first)
                        GrowVertex(first, grown);
                    if (data.EndVertex is { } last)
                        GrowVertex(last, grown);
                    return;
                }
            }
            BrepClearanceStatus? clearance = null;
            if (scope == BrepToleranceScope.Stitched && distance <= zone + GetFaceGapTolerance(GetFace(occurrence.Face)))
            {
                if (!edgeClearance.TryGetValue(edge, out var status))
                    edgeClearance[edge] = status = GetEdgeClearance(edge, cancellationToken).Status;
                if (status == BrepClearanceStatus.Clear)
                    return;
                clearance = status;
            }
            issues.Add(new(occurrence, BrepToleranceGapKind.EdgeFace, null, distance, zone, clearance));
        }

        double ZoneForMeasurement(double stored) => stored == 0 ? exactEntityZone : stored;
    }
}
