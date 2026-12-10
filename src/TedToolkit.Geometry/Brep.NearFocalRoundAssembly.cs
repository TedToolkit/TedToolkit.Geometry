// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts the joined near-focal round and smooth End in blend/fillet_executive/p3.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal bool TryAssembleNearFocalRoundPair(ReadOnlySpan<BrepEdgeRound> selection, double tolerance, CancellationToken token,
        [NotNullWhen(true)] out Brep? result, out BrepFaceId[] made)
    {
        result = null;
        made = [];
        token.ThrowIfCancellationRequested();
        try
        {
            if (PrepareNearFocalRoundPair(selection, tolerance, token) is not { } pair ||
                PrepareNearFocalUpperClosure(pair, selection[0].Radius, tolerance, token) is not { } terminal ||
                PrepareNearFocalOpening(pair, terminal, tolerance, token) is not { } opening ||
                BuildNearFocalReplacement(pair, terminal, tolerance, token) is not { } fill ||
                CloseNearFocalOpening(opening, fill, tolerance, token) is not { } body)
                return false;
            result = body;
            made = Enumerable.Range(Faces.Length, fill.Faces.Length).Select(index => new BrepFaceId(index)).ToArray();
            return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }
    }

    private Brep? CloseNearFocalOpening(NearFocalOpening opening, Brep fill, double tolerance, CancellationToken token)
    {
        var retained = opening.Retained;
        var fillBoundary = Enumerable.Range(0, fill.Edges.Length).Where(index => fill.GetRadialEdgeUses(new(index)).Length == 1)
            .Select(index => index + retained.Edges.Length).ToHashSet();
        if (fillBoundary.Count != opening.Boundary.Length || ReadRetryRetainedOutwardSenses(retained) is not { } senses)
            return null;
        var sewn = BrepStitcher.ClosePreparedOpening(retained, fill, tolerance, senses, token, out var origins);
        if (!IsValidRolloverClosure(sewn, opening.Boundary.Length, token) ||
            sewn.Body.Faces.Length != retained.Faces.Length + fill.Faces.Length)
            return null;

        var retainedBoundary = opening.Boundary.Select(id => id.Index).ToHashSet();
        var mapping = new Dictionary<BrepEdgeId, BrepEdgeId>();
        var sewnEdges = new HashSet<BrepEdgeId>();
        var mates = new Dictionary<BrepEdgeId, BrepEdgeId>();
        for (var i = 0; i < origins.Length; i++)
        {
            var edge = new BrepEdgeId(i);
            if (origins[i] is [var id] && id < retained.Edges.Length)
                mapping.Add(new(id), edge);
            else if (origins[i].Any(id => retainedBoundary.Contains(id) || fillBoundary.Contains(id)))
            {
                if (origins[i] is not [var stockEdge, var fillEdge] || !retainedBoundary.Remove(stockEdge) ||
                    !fillBoundary.Remove(fillEdge) || sewn.Body.GetRadialEdgeUses(edge).Length != 2)
                    return null;
                mates.Add(new(stockEdge), new(fillEdge - retained.Edges.Length));
                sewnEdges.Add(edge);
            }
        }
        if (retainedBoundary.Count != 0 || fillBoundary.Count != 0 || sewnEdges.Count != opening.Boundary.Length)
            return null;
        var matched = sewn.Body.MatchSewnTrimIntervals(sewnEdges, token, makePortable: true);
        // The two welded cuts can reverse the prepared planar End trims. Keep their exact
        // affine clocks as explicit splines for whole-lift and outward-solid checking.
        var endFace = new BrepFaceId(retained.Faces.Length + fill.Faces.Length - 1);
        if (matched.NormalizeNearFocalEndTrims(endFace, sewnEdges) is not { } candidate)
            return null;
        for (var i = 0; i < opening.HeldPieces.Length; i++)
        {
            var held = opening.HeldPieces[i];
            if (!mapping.TryGetValue(held, out var mapped) ||
                !SameNearFocalHeldEdge(retained, held, opening.HeldStations[i], candidate, mapped, fill, mates, tolerance) ||
                !retained.RetainsRetryEdgeTrims(held, candidate, mapped, clip: false))
                return null;
        }
        foreach (var edge in sewnEdges)
            if (!candidate.TryBoundEdgeTrimGap(edge, tolerance, out _, token, usePiecewiseSplineProof: true))
                return null;
        for (var i = 0; i < fill.Faces.Length; i++)
            if (!ReferenceEquals(fill.Faces[i].Surface, candidate.Faces[retained.Faces.Length + i].Surface))
                return null;
        if (!candidate.CheckBrep(BrepValidationLevel.Full, cancellationToken: token).IsValid ||
            !candidate.CheckOutwardSolid(cancellationToken: token).IsOutward)
            return null;
        var volume = candidate.GetVolume(1e-8);
        return volume > 0 && volume < GetVolume(1e-8) ? candidate : null;
    }

    private static bool SameNearFocalHeldEdge(Brep retained, BrepEdgeId original, BrepVertexId station, Brep candidate,
        BrepEdgeId mapped, Brep fill, Dictionary<BrepEdgeId, BrepEdgeId> mates, double tolerance)
    {
        var before = retained.GetEdge(original);
        var after = candidate.GetEdge(mapped);
        return ReferenceEquals(before.Curve, after.Curve) && Equals(before.CurveLabel, after.CurveLabel) &&
            before.Interval == after.Interval && before.Tolerance == after.Tolerance && before.MassAttribute == after.MassAttribute &&
            before.RayTraversalIsReversed == after.RayTraversalIsReversed &&
            before.StartVertex is { } from && after.StartVertex is { } mappedFrom &&
            before.EndVertex is { } to && after.EndVertex is { } mappedTo &&
            SameVertex(from, mappedFrom) && SameVertex(to, mappedTo);

        bool SameVertex(BrepVertexId prior, BrepVertexId next)
        {
            var authored = retained.GetVertex(prior);
            var sewn = candidate.GetVertex(next);
            if (authored.Point != sewn.Point || authored.MassAttribute != sewn.MassAttribute)
                return false;
            if (authored.Tolerance == sewn.Tolerance)
                return true;
            if (prior != station || !(sewn.Tolerance > authored.Tolerance))
                return false;

            // Only a vertex introduced at this cut can absorb the bookkeeping zone of its one
            // welded fill mate. Find the same mate on every incident paired boundary edge.
            BrepVertexId? mate = null;
            foreach (var (retainedEdge, fillEdge) in mates)
            {
                var kept = retained.GetEdge(retainedEdge);
                if (kept.StartVertex != station && kept.EndVertex != station)
                    continue;
                var piece = fill.GetEdge(fillEdge);
                if (piece.StartVertex is not { } first || piece.EndVertex is not { } last)
                    return false;
                var atFirst = RetryPointsAgree(authored.Point, fill.GetVertex(first).Point, tolerance / 8);
                var atLast = RetryPointsAgree(authored.Point, fill.GetVertex(last).Point, tolerance / 8);
                if (atFirst == atLast)
                    return false;
                var reached = atFirst ? first : last;
                if (mate is { } priorMate && priorMate != reached)
                    return false;
                mate = reached;
            }
            if (mate is not { } fillMate)
                return false;
            var paired = fill.GetVertex(fillMate);
            if (!CurveGapQueries.TryBoundPointDistance(authored.Point, paired.Point, out var gap))
                return false;
            var zone = ((RoundedInterval)gap).TightMultiply(2).TightAdd(paired.Tolerance).High;
            return sewn.Tolerance <= Math.Max(authored.Tolerance, zone);
        }
    }

    private Brep? NormalizeNearFocalEndTrims(BrepFaceId end, HashSet<BrepEdgeId> welded)
    {
        var face = GetFace(end);
        if (face.Plane is null || face.Loops is not [var id])
            return null;
        var loop = GetLoop(id);
        var trims = new BrepTrim[loop.TrimCount];
        for (var i = 0; i < trims.Length; i++)
        {
            var trim = loop.GetTrim(i);
            if (trim.Edge is { } edge && welded.Contains(edge) && trim.ParameterCurve is NormalizedCurveSpan span)
            {
                var clock = GetEdge(edge).Interval;
                if (span.ReadFullSourceClock() is null ||
                    BrepCurveGeometry.ReadExactAffineSpline(span, clock) is not { } spline)
                    return null;
                trim = trim with { ParameterCurve = spline };
            }
            trims[i] = trim;
        }
        var loops = (BrepLoop[])_loops.Clone();
        loops[id.Index] = new(trims, loop.Vertex);
        return new(_vertices, _edges, loops, _faces, _shells, _regions, _authoredRadialUses, tolerance: Tolerance);
    }
}
