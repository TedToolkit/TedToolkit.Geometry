// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts coincident fragment pairing from solidcore/src/boolean/merge/p4.rs.

namespace TedToolkit.Geometry;

internal sealed partial class ProtoTopologyManager
{
    internal bool HasMatchedBooleanCapLens(ReadOnlySpan<ProtoEdgeId> sections,
        ProtoFaceSectionImprint source, BrepFaceId fragment, ProtoFaceSectionImprint other, BrepFaceId partner,
        bool sourceIsSecond, CancellationToken cancellationToken)
    {
        if (!KeepDistinctBooleanRims)
            return false;
        if (sections.Length == 4)
            return HasSplitCapLens(sections, source, fragment, other, partner, sourceIsSecond, cancellationToken);
        if (sections is not [var first, var second] || first == second ||
            !HasBothArcs(source, fragment, sourceIsSecond, first, second) ||
            !HasBothArcs(other, partner, !sourceIsSecond, first, second))
            return false;

        // Both planar loops must have the two reciprocal cap arcs as their entire boundary.
        // That excludes the three-edge exterior fragments and repeated or aliased guides.
        return ProvesDistinctBooleanRimRuns(GetEdge(first).PrimaryCurve, GetEdge(second).PrimaryCurve, cancellationToken);
    }

    private static bool HasBothArcs(ProtoFaceSectionImprint imprint, BrepFaceId id, bool isSecond,
        ProtoEdgeId first, ProtoEdgeId second)
    {
        if (imprint.Body.GetFace(id).Loops is not [var loopId] ||
            !imprint.Edges.TryGetValue((first, isSecond), out var a) ||
            !imprint.Edges.TryGetValue((second, isSecond), out var b) || a == b)
            return false;

        var loop = imprint.Body.GetLoop(loopId);
        if (loop.TrimCount != 2)
            return false;
        var c = loop.GetTrim(0).Edge;
        var d = loop.GetTrim(1).Edge;
        return c == a && d == b || c == b && d == a;
    }

    private bool HasSplitCapLens(ReadOnlySpan<ProtoEdgeId> sections, ProtoFaceSectionImprint source,
        BrepFaceId fragment, ProtoFaceSectionImprint other, BrepFaceId partner, bool sourceIsSecond,
        CancellationToken cancellationToken)
    {
        Span<ProtoEdgeId> cycle = stackalloc ProtoEdgeId[4];
        Span<ProtoEdgeId> otherCycle = stackalloc ProtoEdgeId[4];
        if (!TryReadCapLensCycle(source, fragment, sourceIsSecond, sections, cycle) ||
            !TryReadCapLensCycle(other, partner, !sourceIsSecond, sections, otherCycle) ||
            !HasSameCapLensOrder(cycle, otherCycle))
            return false;

        var first = GetEdge(cycle[0]);
        var next = GetEdge(cycle[1]);
        var across = GetEdge(cycle[2]);
        var previous = GetEdge(cycle[3]);
        var nextSharesEnds = HasSameEndpoints(first, next);
        var previousSharesEnds = HasSameEndpoints(first, previous);
        if (nextSharesEnds == previousSharesEnds || HasSameEndpoints(first, across))
            return false;
        if (previousSharesEnds)
            (next, previous) = (previous, next);

        // The reciprocal half-rims meet at the two true crossings. Each source rim continues
        // through its own occurrence of the common proto seam vertex on the imprinted loop.
        if (!HasSameEndpoints(across, previous) ||
            SharesVertex(first.Start, across) == SharesVertex(first.End, across) ||
            ReadSplitLensRim(first) is not { } firstRim || ReadSplitLensRim(next) is not { } nextRim ||
            firstRim.IsSecond == nextRim.IsSecond ||
            ReadSplitLensRim(previous) != firstRim || ReadSplitLensRim(across) != nextRim)
            return false;

        cancellationToken.ThrowIfCancellationRequested();
        return ProvesDistinctBooleanRimRuns(first.PrimaryCurve, next.PrimaryCurve, cancellationToken) &&
            ProvesDistinctBooleanRimRuns(across.PrimaryCurve, previous.PrimaryCurve, cancellationToken);

        static bool HasSameEndpoints(ProtoEdge a, ProtoEdge b) =>
            a.Start is { } && a.End is { } && a.Start != a.End &&
            (a.Start == b.Start && a.End == b.End || a.Start == b.End && a.End == b.Start);

        static bool SharesVertex(ProtoVertexId? vertex, ProtoEdge edge) => vertex == edge.Start || vertex == edge.End;
    }

    private static bool TryReadCapLensCycle(ProtoFaceSectionImprint imprint, BrepFaceId face, bool isSecond,
        ReadOnlySpan<ProtoEdgeId> sections, Span<ProtoEdgeId> cycle)
    {
        if (imprint.Body.GetFace(face).Loops is not [var loopId])
            return false;
        var loop = imprint.Body.GetLoop(loopId);
        if (loop.TrimCount != cycle.Length)
            return false;

        Span<BrepEdgeId> mapped = stackalloc BrepEdgeId[4];
        for (var i = 0; i < sections.Length; i++)
        {
            if (!imprint.Edges.TryGetValue((sections[i], isSecond), out var edge) || mapped[..i].Contains(edge))
                return false;
            mapped[i] = edge;
        }

        Span<BrepVertexId> starts = stackalloc BrepVertexId[4];
        BrepVertexId previousEnd = default;
        for (var i = 0; i < cycle.Length; i++)
        {
            var trim = loop.GetTrim(i);
            if (trim.Edge is not { } id)
                return false;
            var index = mapped.IndexOf(id);
            if (index < 0 || cycle[..i].Contains(sections[index]))
                return false;

            var edge = imprint.Body.GetEdge(id);
            var from = trim.IsReversed ? edge.EndVertex : edge.StartVertex;
            var to = trim.IsReversed ? edge.StartVertex : edge.EndVertex;
            if (from is not { } start || to is not { } end || start == end ||
                (i > 0 && start != previousEnd) || starts[..i].Contains(start))
                return false;
            starts[i] = start;
            previousEnd = end;
            cycle[i] = sections[index];
        }
        return previousEnd == starts[0];
    }

    private static bool HasSameCapLensOrder(ReadOnlySpan<ProtoEdgeId> cycle, ReadOnlySpan<ProtoEdgeId> other)
    {
        var start = other.IndexOf(cycle[0]);
        if (start < 0)
            return false;
        var forward = true;
        var backward = true;
        for (var i = 1; i < cycle.Length; i++)
        {
            forward &= cycle[i] == other[(start + i) % cycle.Length];
            backward &= cycle[i] == other[(start + cycle.Length - i) % cycle.Length];
        }
        return forward || backward;
    }

    private readonly record struct SplitLensRim(bool IsSecond, Brep Body, BrepEdgeId Edge, Brep Receiver, BrepFaceId ReceivingCap);

    private static SplitLensRim? ReadSplitLensRim(ProtoEdge edge)
    {
        if (edge.PrimaryCurve.Definition?.Sources is not { } sources)
            return null;
        if (sources.Second.IsOnFace && sources.Second.Witness.Face is { } secondCap && sources.First.Witness.Edge is { } firstRim)
            return new(false, sources.First.Body, firstRim, sources.Second.Body, secondCap);
        if (sources.First.IsOnFace && sources.First.Witness.Face is { } firstCap && sources.Second.Witness.Edge is { } secondRim)
            return new(true, sources.Second.Body, secondRim, sources.First.Body, firstCap);
        return null;
    }
}
