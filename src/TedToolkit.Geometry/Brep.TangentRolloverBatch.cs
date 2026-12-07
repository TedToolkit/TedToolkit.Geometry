// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts round_apart in blend/fillet_executive/session/tangent_rollover.rs and the band check in session.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private const double BatchRolloverTangency = .001;

    internal readonly record struct TangentRolloverBatchRoute(bool Sampled, bool CheckedBand = false);

    internal bool TryPlanTangentRolloverBatch(BrepEdgeId[] edges, double radius, double tolerance,
        CancellationToken cancellationToken, out TangentRolloverBatchRoute[] routes, bool[]? chainGuides = null)
    {
        routes = new TangentRolloverBatchRoute[edges.Length];
        var plan = routes;
        var inputs = new BrepBlendEdgeOffsets?[edges.Length];
        var closed = new WholeTangentRolloverSelection?[edges.Length];
        var ends = new HashSet<BrepVertexId>[edges.Length];
        var vertices = new Dictionary<BrepFaceId, BrepVertexId[]>();
        var bands = new HashSet<(int First, int Second, BrepFaceId Face)>();
        try
        {
            for (var i = 0; i < edges.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                ends[i] = ReadEnds(edges[i]);
                if (!TryReadRollingBallGuide(edges[i], radius, radius, out var guide))
                    continue;
                inputs[i] = guide.Offsets;
                if (TrySelectWholeTangentRollover(guide.Offsets, out var choice, BatchRolloverTangency, cancellationToken))
                    closed[i] = choice;
            }
            for (var i = 0; i < edges.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (inputs[i] is not { } offsets)
                    continue;
                var beside = new HashSet<(int Other, BrepFaceId Face)>();
                var apart = FindNeighbors(i, offsets, beside);
                plan[i] = new(chainGuides?[i] == true || !apart || !closed[i].HasValue);
                if (!plan[i].Sampled && closed[i] is { } decision &&
                    (decision.First.HasValue || decision.Second.HasValue))
                {
                    foreach (var (other, face) in beside)
                        bands.Add((Math.Min(i, other), Math.Max(i, other), face));
                }
            }

            var prepared = new Dictionary<int, (BrepBlendSectionContacts Contacts, RebuiltRoundRails Rails)>();
            foreach (var (a, b, face) in bands)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (!Prepare(a) || !Prepare(b))
                    return false;
                var first = FindRail(prepared[a], face);
                var second = FindRail(prepared[b], face);
                if (first is null || second is null)
                    continue;
                if (!RoundBandClearsRail(first, second, edges[b], tolerance, cancellationToken) ||
                    !RoundBandClearsRail(second, first, edges[a], tolerance, cancellationToken))
                    return false;
                plan[a] = plan[a] with { CheckedBand = true };
                plan[b] = plan[b] with { CheckedBand = true };
            }
            return true;

            bool FindNeighbors(int index, BrepBlendEdgeOffsets offsets, HashSet<(int Other, BrepFaceId Face)> beside)
            {
                for (var j = 0; j < ends.Length; j++)
                    if (j != index && ends[index].Overlaps(ends[j]))
                        return false;
                foreach (var from in new[] { offsets.FirstFace, offsets.SecondFace })
                foreach (var edge in GetFaceEdgeIds(from))
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    if (edge == offsets.Edge || ReadTangentRolloverDestination(from, edge, BatchRolloverTangency) is not { } beyond)
                        continue;
                    var source = FaceVertices(from);
                    var destination = FaceVertices(beyond.Face);
                    var seam = ReadEnds(edge);
                    for (var j = 0; j < ends.Length; j++)
                    {
                        if (j == index)
                            continue;
                        if (ends[j].Overlaps(source))
                            return false;
                        if (!ends[j].Overlaps(destination))
                            continue;
                        if (closed[j] is not { } other || other.First?.Edge == edge || other.Second?.Edge == edge ||
                            ends[j].Overlaps(seam))
                            return false;
                        beside.Add((j, beyond.Face));
                    }
                }
                return true;
            }

            bool Prepare(int index)
            {
                if (prepared.ContainsKey(index))
                    return true;
                if (inputs[index] is not { } offsets)
                    return false;
                var choice = closed[index].GetValueOrDefault();
                if (plan[index].Sampled &&
                    !TrySelectSampledTangentRollover(offsets, out choice, BatchRolloverTangency, tolerance, cancellationToken))
                    return false;
                if (!TryRebuildWholeRolloverRails(offsets, choice, tolerance, BatchRolloverTangency, cancellationToken,
                        out var contacts, out var rails))
                    return false;
                prepared.Add(index, (contacts, rails));
                return true;
            }

            BrepVertexId[] FaceVertices(BrepFaceId face)
            {
                if (!vertices.TryGetValue(face, out var found))
                    vertices.Add(face, found = GetFaceBoundary(GetFace(face)).Vertices);
                return found;
            }
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or NotSupportedException)
        {
            return false;
        }
    }

    private HashSet<BrepVertexId> ReadEnds(BrepEdgeId id)
    {
        var edge = GetEdge(id);
        var ends = new HashSet<BrepVertexId>();
        if (edge.StartVertex is { } start)
            ends.Add(start);
        if (edge.EndVertex is { } end)
            ends.Add(end);
        return ends;
    }

    private static BSplineCurve? FindRail((BrepBlendSectionContacts Contacts, RebuiltRoundRails Rails) round, BrepFaceId face) =>
        round.Contacts.First.Face == face ? round.Rails.FirstRail :
        round.Contacts.Second.Face == face ? round.Rails.SecondRail : null;

    // The open entry separates shared vertices before this check, so each band has one guide.
    // Crossings also contribute stations so a short overlap between regular samples is considered.
    private bool RoundBandClearsRail(BSplineCurve candidate, BSplineCurve band, BrepEdgeId guide, double tolerance,
        CancellationToken cancellationToken)
    {
        var zone = Math.Max(Tolerance, tolerance);
        var apart = 10 * zone;
        var domain = new ParameterInterval(candidate.DomainStart, candidate.DomainEnd);
        var bandRange = new ParameterInterval(band.DomainStart, band.DomainEnd);
        var railStart = band.Evaluate(bandRange.Min);
        var railEnd = band.Evaluate(bandRange.Max, SplineKnotSide.Left);
        var bandEdge = new BrepEdge(band, bandRange, null, null);
        var stations = new SortedSet<double>();
        for (var i = 1; i < 16; i++)
            stations.Add(domain.Evaluate(i / 16d));
        var crossings = candidate.IntersectCurve(band, zone).Points;
        if (crossings.Length > 0)
        {
            var last = domain.Min;
            foreach (var hit in crossings)
            {
                if (hit.FirstParameter > last)
                    stations.Add(double.Lerp(last, hit.FirstParameter, .5));
                last = hit.FirstParameter;
            }
            if (last < domain.Max)
                stations.Add(double.Lerp(last, domain.Max, .5));
        }
        var solve = new CurvePointSearchOptions(CurvePointQuery.Closest, zone, SingleResult: true);
        foreach (var at in stations)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var point = candidate.Evaluate(at);
            var hits = BrepCurveGeometry.SolvePoint(bandEdge, point, solve);
            if (hits.Length == 0)
                return false;
            var rail = hits[0].Point;
            if (rail.OffsetFrom(railStart).Length <= zone || rail.OffsetFrom(railEnd).Length <= zone)
                continue;
            if (ClosestPointOnEdge(guide, rail, zone) is not { } foot)
                return false;
            var chord = foot.Point.OffsetFrom(rail);
            if (!chord.TryGetLengthAndDirection(out var width, out var direction) || width <= 2 * apart)
                continue;
            var across = BrepCurveGeometry.SolvePoint(bandEdge, foot.Point, solve);
            if (across.Length > 0 && width > 2 * across[0].Distance + apart)
                continue;
            var overlap = point.OffsetFrom(rail).Dot(direction);
            if (overlap > zone && overlap < width - apart && point.OffsetFrom(foot.Point).Length < width)
                return false;
        }
        return true;
    }
}
