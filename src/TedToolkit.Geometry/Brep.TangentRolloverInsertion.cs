// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts the tangent pieces of fillet_solver/p5/recovery.rs and the trim-and-insert path in fillet_executive/p3.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Inserts a round that changes one support at one tangent edge.</summary>
    /// <param name="step">The scheduled tangent side hit.</param>
    /// <param name="offsets">The original open guide edge and the signed round offsets on its two faces.</param>
    /// <param name="crossing">The solved crossing on the original supports.</param>
    /// <param name="body">The closed replacement solid on success.</param>
    /// <param name="reverseGuide">Whether the old support is used from the guide's upper end to the crossing.</param>
    /// <param name="tolerance">The finite positive model-space allowance for the round, trims and sewing.</param>
    /// <param name="tangencyToleranceRadians">The angular allowance at the support change and shared section, in [0, π/2].</param>
    /// <param name="cancellationToken">Cancels tracing, trim partition and topology checks.</param>
    /// <returns>True when the rail and end sections enclose the original sharp edge and its replacement sews into the shell.</returns>
    /// <remarks>Each end rib must lie on the support of a cap incident to a guide vertex.
    /// A planar cap can extend across an exterior rib between two boundary contacts.
    /// The rails bound the discarded side fragments, which are traced from the original guide through the face adjacency.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">An ID, offset, or tolerance is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public bool TryInsertTangentBlendRollover(BlendRolloverStep step, BrepBlendEdgeOffsets offsets,
        BrepBlendRailCrossing crossing, [NotNullWhen(true)] out Brep? body, bool reverseGuide = false,
        double tolerance = 1e-6, double tangencyToleranceRadians = .001, CancellationToken cancellationToken = default) =>
        TryInsertTangentBlendRollover(step, offsets, crossing, reverseGuide, tolerance, tangencyToleranceRadians,
            cancellationToken, out body, out _);

    internal sealed record TangentRolloverPlacement(BrepFaceId FirstRoundFace, BrepFaceId?[] RetainedFaces,
        Dictionary<BrepEdgeId, BrepEdgeId> RetainedEdges);

    private sealed record RolloverCapExtension(BSplineCurve Rib, BSplineCurve OnCap, BrepVertexId Corner,
        CylinderCapContinuation? Continuation);

    private bool TryInsertTangentBlendRollover(BlendRolloverStep step, BrepBlendEdgeOffsets offsets,
        BrepBlendRailCrossing crossing, bool reverseGuide, double tolerance, double tangencyToleranceRadians,
        CancellationToken cancellationToken, [NotNullWhen(true)] out Brep? body,
        [NotNullWhen(true)] out TangentRolloverPlacement? placement)
    {
        ValidateRailCrossingOffsets(offsets.FirstOffset, offsets.SecondOffset, tolerance);
        ValidateSectorAngle(tangencyToleranceRadians);
        cancellationToken.ThrowIfCancellationRequested();
        var guide = RequireEdgeForQuery(offsets.Edge);
        body = null;
        placement = null;
        if (!IsManifoldSolid || guide.StartVertex is not { } low || guide.EndVertex is not { } high || low == high)
            return false;
        var start = reverseGuide ? guide.Interval.Max : guide.Interval.Min;
        var end = reverseGuide ? guide.Interval.Min : guide.Interval.Max;
        if (!TryPrepareTangentRollover(step, offsets, crossing, start, end,
                tolerance, tangencyToleranceRadians, cancellationToken, out var prepared))
            return false;

        return TryPlaceTangentRollover(offsets.Edge, prepared.Sheet.Body, [prepared.Before, prepared.After],
            (prepared.Before.EndSection, reverseGuide ? high : low), (prepared.After.EndSection, reverseGuide ? low : high),
            [], tolerance, cancellationToken, out body, out placement);
    }

    private bool TryPlaceTangentRollover(BrepEdgeId guide, Brep replacement, ReadOnlySpan<RollSkin> skins,
        (BSplineCurve Curve, BrepVertexId Corner) start, (BSplineCurve Curve, BrepVertexId Corner) end,
        ReadOnlySpan<BrepFaceId> consumed, double tolerance, CancellationToken cancellationToken,
        [NotNullWhen(true)] out Brep? body, [NotNullWhen(true)] out TangentRolloverPlacement? placement,
        bool checkOtherFaces = false, bool continueCylinderCap = false)
    {
        body = null;
        placement = null;
        var cylinderSkin = continueCylinderCap && skins.Length == 1 ? skins[0] : (RollSkin?)null;
        try
        {
            var cutters = new Dictionary<BrepFaceId, List<FaceCutGuide>>();
            var extensions = new Dictionary<BrepFaceId, RolloverCapExtension>();
            var consumedFaces = new HashSet<BrepFaceId>(consumed.ToArray());
            foreach (var skin in skins)
                AddRails(skin);
            if (!AddEnd(start.Curve, start.Corner, out var startCap) || !AddEnd(end.Curve, end.Corner, out var endCap) ||
                cutters.Keys.Any(consumedFaces.Contains))
                return false;
            if (checkOtherFaces && !ExactRoundBuilder.ClearsOpenRoundFaces(this, skins[0].Contacts.First.Face,
                    skins[0].Contacts.Second.Face, startCap, endCap, replacement.GetFace(new(0)).Surface, tolerance))
                return false;

            var divided = this;
            var fragments = new HashSet<BrepFaceId>(consumedFaces);
            var barriers = new HashSet<BrepEdgeId>();
            var partitions = new List<(BrepFaceId First, BrepFaceId Second)>();
            foreach (var (faceId, cuts) in cutters)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (divided.SplitFaceByTraces(faceId, cuts, Math.Max(Tolerance, tolerance), cancellationToken) is not { } split ||
                    split.Regions.Length != 2)
                    return false;
                divided = split.Body;
                var left = split.Regions[0].Face;
                var right = split.Regions[1].Face;
                var added = divided.GetFaceEdgeIds(left).Intersect(divided.GetFaceEdgeIds(right)).ToArray();
                if (added.Length != cuts.Count)
                    return false;
                barriers.UnionWith(added);
                fragments.Add(left);
                fragments.Add(right);
                partitions.Add((left, right));
            }

            var detached = new HashSet<BrepEdgeId>();
            var continuedEdges = new HashSet<BrepEdgeId>();
            foreach (var (cap, extension) in extensions)
            {
                cancellationToken.ThrowIfCancellationRequested();
                BrepEdgeId? continuation = null;
                if (extension.Continuation is { } expected)
                {
                    foreach (var candidate in barriers)
                    {
                        var edge = divided.GetEdge(candidate);
                        var remote = edge.StartVertex == extension.Corner ? edge.EndVertex
                            : edge.EndVertex == extension.Corner ? edge.StartVertex : null;
                        if (remote is not { } vertex ||
                            divided.GetVertex(vertex).Point.OffsetFrom(expected.Contact).Length > tolerance)
                            continue;
                        if (continuation.HasValue)
                            return false;
                        continuation = candidate;
                    }
                    if (continuation is not { } shared || !continuedEdges.Add(shared))
                        return false;
                }
                if (!divided.TryExtendTangentRolloverCap(cap, extension.Rib, extension.OnCap, extension.Corner, tolerance,
                        cancellationToken, out var expanded, out var rib, out var removed, continuation) || removed.Any(detached.Contains))
                    return false;
                divided = expanded;
                barriers.Add(rib);
                detached.UnionWith(removed);
            }

            var original = divided.GetRadialEdgeUses(guide);
            if (original.Length != 2 || !TryReadRolloverDiscard(divided, original[0].Face, fragments, barriers, detached,
                    cancellationToken, out var discard) || !discard.Contains(original[1].Face) ||
                !consumedFaces.IsSubsetOf(discard) ||
                partitions.Any(pair => discard.Contains(pair.First) == discard.Contains(pair.Second)))
                return false;
            foreach (var edge in detached)
            {
                var adjacent = divided.GetRadialEdgeUses(edge);
                if (adjacent.Length != 1 || !discard.Contains(adjacent[0].Face))
                    return false;
            }
            var retained = divided.RemoveFacesWithMaps([.. discard], out var beforeSew, out var retainedVertices, out var keep,
                cancellationToken);
            foreach (var extension in extensions.Values)
            {
                if (extension.Continuation is null || !retainedVertices.TryGetValue(extension.Corner, out var joint) ||
                    retained.TryJoinAtVertex(joint, [], joinPlanarSplineEdges: false, cancellationToken,
                        joinSharedCylinderRim: true) is not { } joined)
                    continue;
                retained = joined.Body;
                foreach (var source in beforeSew.Keys.ToArray())
                    if (joined.Edges.TryGetValue(beforeSew[source], out var mapped))
                        beforeSew[source] = mapped;
                    else
                        beforeSew.Remove(source);
                foreach (var source in retainedVertices.Keys.ToArray())
                    if (joined.Vertices.TryGetValue(retainedVertices[source], out var mapped))
                        retainedVertices[source] = mapped;
                    else
                        retainedVertices.Remove(source);
            }
            var sewn = BrepStitcher.ClosePreparedOpening(retained, replacement, tolerance, out var origins);
            if (!IsValidRolloverClosure(sewn, barriers.Count - continuedEdges.Count, cancellationToken) ||
                sewn.Body.Faces.Length != retained.Faces.Length + replacement.Faces.Length)
                return false;
            var result = sewn.Body.MatchSewnTrimIntervals(0, cancellationToken, makePortable: true);
            var faces = new BrepFaceId?[_faces.Length];
            var index = 0;
            for (var i = 0; i < faces.Length; i++)
            {
                if (!keep[i])
                    continue;
                if (!cutters.ContainsKey(new(i)) && !extensions.ContainsKey(new(i)))
                    faces[i] = new(index);
                index++;
            }
            var afterSew = new BrepEdgeId?[retained.Edges.Length];
            for (var i = 0; i < origins.Length; i++)
            foreach (var id in origins[i])
                if (id < afterSew.Length)
                    afterSew[id] = new(i);
            var edges = new Dictionary<BrepEdgeId, BrepEdgeId>();
            foreach (var (old, compact) in beforeSew)
            {
                if (old.Index >= _edges.Length || afterSew[compact.Index] is not { } mapped)
                    continue;
                var source = GetEdge(old);
                var edited = result.GetEdge(mapped);
                if (ReferenceEquals(source.Curve, edited.Curve) && source.Interval == edited.Interval)
                    edges.Add(old, mapped);
            }
            placement = new(new(retained.Faces.Length), faces, edges);
            body = result;
            return true;

            void AddRails(RollSkin skin)
            {
                AddRail(skin.Contacts.First.Face, skin.Rails.FirstRail, skin.Rails.FirstParameters);
                AddRail(skin.Contacts.Second.Face, skin.Rails.SecondRail, skin.Rails.SecondParameters);
            }

            void AddRail(BrepFaceId id, BSplineCurve rail, BSplineCurve2d parameters)
            {
                var surface = GetFace(id).Surface;
                var trace = new CurveOnSurface(surface, parameters.EmbeddedCurve.ToFiniteCartesianSpline());
                Add(id, rail, trace);
            }

            bool AddEnd(BSplineCurve rib, BrepVertexId corner, out BrepFaceId capId)
            {
                capId = default;
                BrepFaceId? selected = null;
                CurveOnSurface? uses = null;
                var extendsCap = false;
                CylinderCapContinuation? continuation = null;
                for (var i = 0; i < _faces.Length; i++)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    var id = new BrepFaceId(i);
                    var face = GetFace(id);
                    if (cutters.ContainsKey(id) || extensions.ContainsKey(id) || consumedFaces.Contains(id) ||
                        !HasCliffCorner(this, id, corner) ||
                        ReadCutterTrace(face, rib, rib, tolerance, cancellationToken) is not { } trace)
                        continue;
                    var planar = ReadJoinPlane(face) is not null;
                    var parts = ClassifyFaceTrace(face, trace, Math.Max(Tolerance, tolerance), cancellationToken,
                        splitAtChartBounds: !planar).Intervals;
                    if (parts.Length != 1)
                        continue;
                    var first = parts[0].Start.Classification;
                    var last = parts[0].End.Classification;
                    var location = parts[0].Midpoint.Classification.Location;
                    var exterior = location == BrepFacePointLocation.Outside && planar;
                    if (location != BrepFacePointLocation.Interior && !exterior)
                        continue;
                    CylinderCapContinuation? next = null;
                    if (!OnBoundary(first) || !OnBoundary(last))
                    {
                        if (!exterior || cylinderSkin is not { } skin || OnBoundary(first) == OnBoundary(last))
                            continue;
                        var firstRail = !OnBoundary(first);
                        if ((firstRail ? first : last).Location != BrepFacePointLocation.Outside ||
                            ReadCylinderCapContinuation(guide, corner, skin,
                                rib.Evaluate(firstRail ? rib.DomainStart : rib.DomainEnd), firstRail, tolerance) is not { } cut)
                            continue;
                        next = cut;
                    }
                    if (selected.HasValue)
                        return false;
                    selected = id;
                    uses = trace;
                    extendsCap = exterior;
                    continuation = next;
                }
                if (selected is not { } cap)
                    return false;
                capId = cap;
                if (extendsCap)
                {
                    extensions.Add(cap, new(rib, uses!.ParameterCurve, corner, continuation));
                    if (continuation is { } next)
                        Add(next.Wall, next.Cut.Spatial, next.Cut.Trace);
                }
                else
                    Add(cap, rib, uses!);
                return true;
            }

            void Add(BrepFaceId id, BSplineCurve cut, CurveOnSurface trace)
            {
                if (!cutters.TryGetValue(id, out var cuts))
                    cutters.Add(id, cuts = []);
                cuts.Add(new(cut, trace));
            }
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }

        static bool OnBoundary(BrepFaceUvClassification item) => item.Edge.HasValue || item.Vertex.HasValue;
    }

    private static bool TryReadRolloverDiscard(Brep divided, BrepFaceId seed, HashSet<BrepFaceId> fragments,
        HashSet<BrepEdgeId> barriers, HashSet<BrepEdgeId> detached, CancellationToken cancellationToken,
        out HashSet<BrepFaceId> discard)
    {
        discard = [seed];
        var pending = new Queue<BrepFaceId>();
        pending.Enqueue(seed);
        while (pending.TryDequeue(out var face))
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!fragments.Contains(face))
                return false;
            foreach (var edge in divided.GetFaceEdgeIds(face))
            {
                if (barriers.Contains(edge))
                    continue;
                var radial = divided.GetRadialEdgeUses(edge);
                // An expanded cap replaced this run by its rib. The run still belongs to the
                // original side fragment until all fragments enclosed by the new rails are removed.
                if (detached.Contains(edge) && radial.Length == 1)
                    continue;
                if (radial.Length != 2)
                    return false;
                foreach (var use in radial)
                    if (discard.Add(use.Face))
                        pending.Enqueue(use.Face);
            }
        }
        return true;
    }
}
