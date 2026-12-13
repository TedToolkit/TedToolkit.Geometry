// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts parameters_split_blended_vertex_fans and the final vertex-fan join in blend/fillet_executive/session.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    /// <summary>Rounds open edges of a solid or one supported sheet corner with a common radius.</summary>
    /// <param name="body">The source solid or two-face orthogonal strip.</param>
    /// <param name="edges">The distinct edges from the source snapshot, in the requested order.</param>
    /// <param name="radius">The finite positive rolling-ball radius in model units.</param>
    /// <param name="rounded">The rounded solid or open sheet on success.</param>
    /// <param name="roundFaces">The first inserted face for each selected edge, in selection order, on success.</param>
    /// <param name="tolerance">The finite positive model distance used to verify the cuts and adjoining trims.</param>
    /// <param name="cancellationToken">Cancels preparation and stops between rounds.</param>
    /// <returns>True when all the selected edges can be replaced and any remaining fan vertices can be joined.</returns>
    /// <remarks>Selected edges on separate face fans are separated before rounding.
    /// Adjacent selected pieces of one continuous guide on the same two supports can share a round face.
    /// Coplanar support divisions at a chain joint can be removed as part of this edit.
    /// A guide with one common round face reports that same ID for each supplied piece. Tangent rollover planning checks the guides together.
    /// A circular guide split by a cylindrical seam can continue through that seam on a temporary chart.
    /// On a sheet, the only supported selection is one shared ruling of two orthogonal axis-aligned planar walls.
    /// The source snapshot stays intact on refusal.</remarks>
    /// <inheritdoc cref="TryInsertOpenChamfers" path="/exception"/>
    public static bool TryInsertOpenRounds(Brep body, ReadOnlySpan<BrepEdgeId> edges, double radius,
        [NotNullWhen(true)] out Brep? rounded, out IReadOnlyList<BrepFaceId> roundFaces, double tolerance = 1e-8,
        CancellationToken cancellationToken = default) =>
        TryInsertOpenBlends(body, edges, nameof(edges), radius, nameof(radius), chamfer: false,
            out rounded, out roundFaces, tolerance, cancellationToken);

    /// <summary>Replaces independent open edges of a solid with equal-setback chamfers.</summary>
    /// <param name="body">The source solid.</param>
    /// <param name="edges">The distinct edges from the source snapshot, in the requested order.</param>
    /// <param name="setback">The finite positive setback along either support, normal to each edge.</param>
    /// <param name="chamfered">The new solid on success.</param>
    /// <param name="chamferFaces">The inserted face IDs in selection order on success.</param>
    /// <param name="tolerance">The finite positive model distance used to verify the cuts and adjoining trims.</param>
    /// <param name="cancellationToken">Cancels preparation and stops between chamfers.</param>
    /// <returns>True when all the selected edges can be replaced and any remaining fan vertices can be joined.</returns>
    /// <remarks>Selected edges can touch at a vertex when they belong to separate face fans. After separating the fans,
    /// the edges must have distinct ends and each chamfer must fit with the other cuts. On a convex planar solid,
    /// supported chamfers can meet across a short unselected edge or at a complete orthogonal three-edge corner.
    /// The three-edge corner route takes straight edges with unit intervals and rebuilds their topology.
    /// A complete rectangular blind pocket perimeter can be chamfered to, short of, or past the floor.
    /// Three supported tangent guides can carry their chamfers to an existing single-branch cusp.
    /// The source snapshot stays intact on refusal.</remarks>
    /// <exception cref="ArgumentNullException">The body is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">An edge ID, setback, or tolerance is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static bool TryInsertOpenChamfers(Brep body, ReadOnlySpan<BrepEdgeId> edges, double setback,
        [NotNullWhen(true)] out Brep? chamfered, out IReadOnlyList<BrepFaceId> chamferFaces, double tolerance = 1e-8,
        CancellationToken cancellationToken = default) =>
        TryInsertOpenBlends(body, edges, nameof(edges), setback, nameof(setback), chamfer: true,
            out chamfered, out chamferFaces, tolerance, cancellationToken) ||
        body.TryChamferFullDepthRectangularPocket(edges, setback, tolerance, cancellationToken,
            out chamfered, out chamferFaces) ||
        body.TryChamferRectangularPocketStrip(edges, setback, tolerance, cancellationToken,
            out chamfered, out chamferFaces) ||
        body.TryInsertTrihedralChamferMitre(edges, setback, out chamfered, out chamferFaces, tolerance, cancellationToken) ||
        body.TryInsertCrossingEndChamfers(edges, setback, out chamfered, out chamferFaces, tolerance, cancellationToken) ||
        TryInsertTangentCuspChamferChain(body, edges, setback, tolerance, cancellationToken, out chamfered, out chamferFaces);

    private static bool TryInsertOpenBlend(Brep body, BrepEdgeId edge, double size, string sizeParameter, bool chamfer,
        [NotNullWhen(true)] out Brep? rounded, out BrepFaceId roundFace, double tolerance)
    {
        roundFace = default;
        if (!TryInsertOpenBlends(body, [edge], nameof(edge), size, sizeParameter, chamfer,
                out rounded, out var faces, tolerance, default))
            return false;
        roundFace = faces[0];
        return true;
    }

    private static bool TryInsertOpenBlends(Brep body, ReadOnlySpan<BrepEdgeId> selected, string edgeParameter,
        double size, string sizeParameter, bool chamfer, [NotNullWhen(true)] out Brep? result,
        out IReadOnlyList<BrepFaceId> addedFaces, double tolerance, CancellationToken cancellationToken)
    {
        ArgumentNullException.ThrowIfNull(body);
        foreach (var edge in selected)
            if ((uint)edge.Index >= (uint)body.Edges.Length)
                throw new ArgumentOutOfRangeException(edgeParameter);
        if (!(size > 0 && double.IsFinite(size)))
            throw new ArgumentOutOfRangeException(sizeParameter);
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));

        cancellationToken.ThrowIfCancellationRequested();
        result = null;
        addedFaces = [];
        if (selected.IsEmpty || size <= tolerance)
            return false;
        if (!body.IsManifoldSolid)
        {
            if (selected is not [var guide])
                return false;
            var built = chamfer
                ? body.TryChamferOpenSheetRuling(guide, size, tolerance, cancellationToken, out result, out var face)
                : body.TryRoundOrthogonalOpenSheet(guide, size, tolerance, cancellationToken, out result, out face) ||
                    body.TryRoundOpenSheetRuling(guide, size, tolerance, cancellationToken, out result, out face);
            if (!built || result is null)
                return false;
            addedFaces = [face];
            return true;
        }

        if (!chamfer && selected.Length == 3 && body.Faces.Length == 7 && body.Edges.Length == 12)
        {
            var requests = selected.ToArray().Select(edge => new BrepEdgeRound(edge, size)).ToArray();
            if (TryRoundShortRibMeeting(body, requests, tolerance, cancellationToken, out result, out var refusal))
            {
                addedFaces = ShortRibMeetingFaces(requests);
                return true;
            }
            if (refusal.HasValue)
                return false;
        }
        if (TryInsertPreparedOpenBlends(body, selected, size, chamfer, tolerance, cancellationToken, out result, out addedFaces))
            return true;
        if (!chamfer &&
            (TryRetryOpenRoundsAcrossSeams(body, selected, size, tolerance, cancellationToken, out result, out addedFaces) ||
             TryRoundSealedCavityUprights(body, selected, size, tolerance, cancellationToken, out result, out addedFaces)))
            return true;
        if (!chamfer && selected.Length == 3 &&
            TryRoundUnderBoxCorner(body, selected, size, tolerance, cancellationToken, out result, out var underCornerFaces))
        {
            addedFaces = underCornerFaces;
            return true;
        }
        if (!chamfer && selected is [var first, var second, var third, var fourth, var fifth] &&
            (body.Faces.Length, body.Edges.Length, body.Vertices.Length, body.Loops.Length) == (7, 15, 10, 7))
        {
            ReadOnlySpan<BrepEdgeRound> rounds =
                [new(first, size), new(second, size), new(third, size), new(fourth, size), new(fifth, size)];
            if (TryRoundShortArcTopPerimeter(body, rounds, tolerance, cancellationToken, out result, out var arcFaces, reportInSelectionOrder: true))
            {
                addedFaces = arcFaces;
                return true;
            }
        }
        if (selected is not [var guideEdge])
            return false;
        if (!TryInsertCylinderNotchBlend(body, guideEdge, size, chamfer, tolerance, cancellationToken, out result, out var endFace) &&
            (chamfer || !TryRoundOpenShaftFlatEnd(body, guideEdge, size, tolerance, out result, out endFace, cancellationToken)))
            return false;
        addedFaces = [endFace];
        return true;
    }

    internal static bool TryInsertCylinderNotchBlend(Brep body, BrepEdgeId guide, double size, bool chamfer, double tolerance,
        CancellationToken token, [NotNullWhen(true)] out Brep? result, out BrepFaceId face) =>
        TryInsertSeamAwayCylinderNotchBlend(body, guide, size, chamfer, tolerance, token, out result, out face) ||
        TryInsertCrossedCylinderNotchBlend(body, guide, size, chamfer, tolerance, token, out result, out face) ||
        TryInsertSharedRimCylinderNotchBlend(body, guide, size, chamfer, tolerance, token, out result, out face);

    private static bool TryInsertPreparedOpenBlends(Brep body, ReadOnlySpan<BrepEdgeId> selected, double size, bool chamfer,
        double tolerance, CancellationToken cancellationToken, [NotNullWhen(true)] out Brep? result,
        out IReadOnlyList<BrepFaceId> addedFaces, bool restoreWholeSections = false)
    {
        result = null;
        addedFaces = [];
        // The edit is staged on a snapshot, so a failed insertion leaves the original fan vertices intact.
        var working = body;
        var checkedVertices = new HashSet<BrepVertexId>();
        var splitPoints = new List<Point3d>();
        try
        {
            foreach (var id in selected)
            {
                var edge = working.GetEdge(id);
                if (edge.StartVertex is not { } start || edge.EndVertex is not { } end || start == end)
                    return false;
                Prepare(start);
                Prepare(end);
            }

            var pending = selected.ToArray();
            Brep.OpenRoundGuides? groups = null;
            if (!HaveDistinctOpenEnds(pending))
            {
                if (chamfer || working.JoinSelectedRoundGuides(pending, cancellationToken) is not { } joined)
                    return false;
                groups = joined;
                working = joined.Body;
                pending = joined.Edges;
                if (!HaveDistinctOpenEnds(pending))
                    return false;
            }

            Brep.TangentRolloverBatchRoute[]? routing = null;
            if (!chamfer && (pending.Length > 1 || groups is not null) &&
                !working.TryPlanTangentRolloverBatch(pending, size, tolerance, cancellationToken, out routing, groups?.IsChain))
                return false;
            var faces = new BrepFaceId[pending.Length];
            for (var i = 0; i < pending.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                faces[i] = new(working.Faces.Length);
                if (!TryInsertOpenBlendCore(working, pending[i], size, chamfer, out var edited, tolerance))
                {
                    if (!chamfer && pending.Length == 1 &&
                        TryPrepareCircularCliffRound(working, pending[i], size, tolerance, out var cliff, cancellationToken) &&
                        working.TryPlaceCircularCliffRound(pending[i], cliff, tolerance, cancellationToken, out edited, restoreWholeSections))
                    {
                        working = edited;
                        continue;
                    }
                    if (chamfer || !working.TryInsertDetectedTangentRollover(pending[i], size, routing?[i] ?? default,
                            hasPriorBatchRound: i > 0, tolerance, cancellationToken,
                            out edited, out var placement))
                        return false;
                    for (var j = i + 1; j < pending.Length; j++)
                    {
                        if (!placement.RetainedEdges.TryGetValue(pending[j], out var mapped))
                            return false;
                        pending[j] = mapped;
                    }
                    for (var j = 0; j < i; j++)
                    {
                        if (placement.RetainedFaces[faces[j].Index] is not { } mapped)
                            return false;
                        faces[j] = mapped;
                    }
                    faces[i] = placement.FirstRoundFace;
                }
                working = edited;
            }

            foreach (var point in splitPoints)
            {
                BrepVertexId? kept = null;
                for (var i = 0; i < working.Vertices.Length; i++)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    var vertex = working.Vertices[i];
                    if (vertex.Point.OffsetFrom(point).Length > vertex.Tolerance)
                        continue;
                    BrepVertexId id = new(i);
                    if (kept is not { } survivor)
                    {
                        kept = id;
                        continue;
                    }
                    if (!working.TryJoinVertexFans(survivor, id, out var joined, out _, cancellationToken))
                        return false;
                    working = joined;
                    i--;
                }
            }

            result = working;
            addedFaces = Array.AsReadOnly(groups is null ? faces : Array.ConvertAll(groups.InputToGuide, index => faces[index]));
            return true;
        }
        catch (InvalidOperationException)
        {
            return false;
        }

        bool HaveDistinctOpenEnds(BrepEdgeId[] edges)
        {
            var ends = new HashSet<BrepVertexId>();
            foreach (var id in edges)
            {
                var edge = working.GetEdge(id);
                if (edge.StartVertex is not { } start || edge.EndVertex is not { } end ||
                    !ends.Add(start) || !ends.Add(end))
                    return false;
            }
            return true;
        }

        void Prepare(BrepVertexId vertex)
        {
            if (!checkedVertices.Add(vertex))
                return;
            working = working.SplitVertexByFans(vertex, out var created, cancellationToken);
            if (created.Count == 0)
                return;
            splitPoints.Add(working.GetVertex(vertex).Point);
            checkedVertices.UnionWith(created);
        }
    }
}
