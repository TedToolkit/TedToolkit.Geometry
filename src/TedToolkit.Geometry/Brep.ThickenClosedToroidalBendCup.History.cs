// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts offset copies, mated edges and lamina walls in solidcore-ops/src/history.rs and offset/offset_executive/p2.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private sealed record CupThickeningLineage(int[][] Faces, int[][] Edges);

    private sealed record CupThickeningStep((BrepEdgeId Source, BSplineCurve Curve, bool IsOffset) NextRim,
        BrepFaceId? OffsetFace = null, (BSplineCurve Curve, BrepEdgeId? Source, BSplineCurve? Original)? Seam = null,
        BrepEdgeId? OtherOffsetRimSource = null);

    private CupThickeningLineage? ReadCupThickeningLineage(Brep closure, Brep solid, int[][] edgeOrigins,
        (BrepEdgeId Hole, BrepEdgeId Lip) ends, BrepEdgeId sourceLip, CupThickeningStep[] steps, BrepEdgeId? omittedOffsetSeam,
        double proof, CancellationToken cancellationToken)
    {
        if (closure._faces.Length != steps.Length || edgeOrigins.Length != solid._edges.Length)
            return null;
        var closureFaceSources = new int[closure._faces.Length][];
        var closureEdgeSources = new int[closure._edges.Length][];
        closureEdgeSources[ends.Lip.Index] = [sourceLip.Index];

        // Walk the closure from the verified lip boundary through each pair of complete rings.
        // A collapsed bend has no offset seam. Its neighboring offset rims are mated and
        // the native merge joins both original edge tags on the shared sharp ring.
        var currentRim = ends.Lip;
        foreach (var step in steps)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var nextFaces = closure.GetRadialEdgeUses(currentRim).ToArray().Select(use => use.Face)
                .Where(face => closureFaceSources[face.Index] is null).ToArray();
            if (nextFaces is not [var face])
                return null;
            var otherEdges = closure.GetFaceEdgeIds(face).Where(edge => edge != currentRim).ToArray();
            var nextRims = otherEdges.Where(edge =>
            {
                var item = closure.GetEdge(edge);
                return item.StartVertex is { } start && item.EndVertex == start;
            }).ToArray();
            if (nextRims is not [var nextRim] || closureEdgeSources[nextRim.Index] is not null ||
                !MatchesCurve(closure, nextRim, step.NextRim.Curve))
                return null;

            if (step.Seam is { } seam)
            {
                var seamEdges = otherEdges.Where(edge => edge != nextRim).ToArray();
                if (seamEdges is not [var seamId] || closureEdgeSources[seamId.Index] is not null ||
                    closure.GetRadialEdgeUses(seamId) is not [var a, var b] ||
                    a.Face != face || b.Face != face || a.IsUpper == b.IsUpper ||
                    !MatchesCurve(closure, seamId, seam.Curve, allowReverse: true))
                    return null;
                if (seam.Source is { } original &&
                    (seam.Original is null || !MatchesCurve(this, original, seam.Original, allowReverse: true)))
                    return null;
                closureEdgeSources[seamId.Index] = seam.Source is { } tagged ? [tagged.Index + _edges.Length] : [];
            }
            else if (otherEdges.Length != 1)
                return null;

            closureFaceSources[face.Index] = step.OffsetFace is { } from ? [from.Index + _faces.Length] : [];
            var rimSource = step.NextRim.Source.Index + (step.NextRim.IsOffset ? _edges.Length : 0);
            closureEdgeSources[nextRim.Index] = step.OtherOffsetRimSource is { } other
                ? [rimSource, other.Index + _edges.Length]
                : [rimSource];
            currentRim = nextRim;
        }
        if (currentRim != ends.Hole || closureFaceSources.Any(source => source is null) ||
            closureEdgeSources.Any(source => source is null))
            return null;

        var faces = new int[solid._faces.Length][];
        for (var i = 0; i < _faces.Length; i++)
            faces[i] = [i]; // RetainsThickenedCupSource has already proved these retained bindings.
        for (var i = 0; i < closure._faces.Length; i++)
        {
            var form = closure._faces[i].NurbsForm;
            var matches = Enumerable.Range(0, solid._faces.Length)
                .Where(index => ReferenceEquals(solid._faces[index].NurbsForm, form)).ToArray();
            if (matches is not [var resultFace] || faces[resultFace] is not null)
                return null;
            faces[resultFace] = closureFaceSources[i];
        }

        var edges = new int[solid._edges.Length][];
        for (var i = 0; i < edgeOrigins.Length; i++)
        {
            var sourceRows = edgeOrigins[i].Select(ReadEdgeSources).ToArray();
            if (sourceRows.Length == 0 || sourceRows.Any(sources => sources is null))
                return null;
            edges[i] = sourceRows.SelectMany(sources => sources!).Distinct().Order().ToArray();
        }
        var omitted = omittedOffsetSeam is { } seamWithoutOffset ? seamWithoutOffset.Index + _edges.Length : -1;
        if (faces.Any(sources => sources is null) ||
            edges.Count(sources => sources.Length == 0) != 1 ||
            edges.Any(sources => sources.Length > 2) ||
            edges.Count(sources => sources.Length == 2) != (omittedOffsetSeam is null ? 0 : 1) ||
            !edges.SelectMany(sources => sources).Order().SequenceEqual(Enumerable.Range(0, 2 * _edges.Length).Where(index => index != omitted)))
            return null;
        return new(faces, edges);

        int[]? ReadEdgeSources(int origin)
        {
            if ((uint)origin < (uint)_edges.Length)
                return [origin];
            var closureIndex = origin - _edges.Length;
            return (uint)closureIndex < (uint)closureEdgeSources.Length ? closureEdgeSources[closureIndex] : null;
        }

        bool MatchesCurve(Brep owner, BrepEdgeId id, BSplineCurve expected, bool allowReverse = false)
        {
            var edge = owner.GetEdge(id);
            if (BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval) is not { } curve)
                return false;
            var domain = new ParameterInterval(expected.DomainStart, expected.DomainEnd);
            return curve.TryBoundCorrespondenceGap(edge.Interval, expected, domain, out var gap,
                       cancellationToken: cancellationToken) && gap <= proof ||
                allowReverse && curve.TryBoundCorrespondenceGap(edge.Interval, expected, domain, out var reverseGap,
                    reverseSecond: true, cancellationToken: cancellationToken) && reverseGap <= proof;
        }
    }
}
