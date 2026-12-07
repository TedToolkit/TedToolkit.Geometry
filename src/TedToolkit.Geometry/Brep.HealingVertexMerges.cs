// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts heal/heal_data/p3.rs::fix_coin_vertices and topology/brep/p5.rs::combine_coincident_vertices.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>A completed vertex merge in the input snapshot's IDs.</summary>
/// <param name="Survivor">The original vertex whose identity the merge keeps.</param>
/// <param name="Removed">The original vertex removed by this edit.</param>
/// <param name="DeletedEdge">The original common edge, if squeezed.</param>
/// <param name="Point">The resulting vertex position.</param>
/// <param name="Tolerance">The resulting vertex tolerance.</param>
public readonly record struct BrepHealingVertexMerge(BrepVertexId Survivor, BrepVertexId Removed, BrepEdgeId? DeletedEdge,
    Point3d Point, double Tolerance);

/// <summary>The candidate body and decisions from healing coincident vertices.</summary>
/// <param name="Body">The resulting immutable snapshot.</param>
/// <param name="Analysis">The pairs selected on the input.</param>
/// <param name="Merges">Completed changes in the order applied.</param>
/// <param name="Refusals">Input pairs for which a complete managed edit could not be constructed.</param>
public sealed record BrepHealingVertexMergeResult(Brep Body, BrepVertexCoincidenceAnalysis Analysis,
    ImmutableArray<BrepHealingVertexMerge> Merges, ImmutableArray<BrepCoincidentVertexPair> Refusals);

public sealed partial class Brep
{
    /// <summary>Merges coincident vertex pairs whose original healing targets are still active.</summary>
    /// <param name="cancellationToken">Cancels the scan or candidate edits.</param>
    /// <returns>The edited body and decisions in input topology IDs.</returns>
    /// <remarks>The vertex with more attached edges supplies the position. Ties keep the first vertex's position.
    /// A merge retires both original target records. Later pairs using either record are skipped until a fresh scan.
    /// The pass stops at the first refused edit and retains earlier changes. Inserting a temporary edge between nonadjacent vertices of a shared face remains unsupported.</remarks>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public BrepHealingVertexMergeResult MergeHealingCoincidentVertices(CancellationToken cancellationToken = default)
    {
        var analysis = FindHealingVertexCoincidences(cancellationToken);
        var body = this;
        var merges = ImmutableArray.CreateBuilder<BrepHealingVertexMerge>();
        var refusals = ImmutableArray.CreateBuilder<BrepCoincidentVertexPair>();
        var map = Enumerable.Range(0, _vertices.Length).ToArray();
        var retired = new bool[map.Length];
        var vertices = map.ToList();
        var edges = Enumerable.Range(0, _edges.Length).ToList();
        foreach (var pair in analysis.Pairs)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (retired[pair.First.Index] || retired[pair.Second.Index])
                continue;
            var first = new BrepVertexId(map[pair.First.Index]);
            var second = new BrepVertexId(map[pair.Second.Index]);
            var candidate = body.TryMergeHealingVertices(first, second, out var removedEdge, cancellationToken);
            if (candidate is null)
            {
                refusals.Add(pair);
                break;
            }
            var survivor = candidate.GetVertex(new(first.Index - (first.Index > second.Index ? 1 : 0)));
            merges.Add(new(new(vertices[first.Index]), new(vertices[second.Index]),
                removedEdge is { } edge ? new(edges[edge.Index]) : null, survivor.Point, survivor.Tolerance));
            retired[pair.First.Index] = retired[pair.Second.Index] = true;
            for (var i = 0; i < map.Length; i++)
                if (map[i] > second.Index)
                    map[i]--;
            vertices.RemoveAt(second.Index);
            if (removedEdge is { } deleted)
                edges.RemoveAt(deleted.Index);
            body = candidate;
        }
        return new(body, analysis, merges.ToImmutable(), refusals.ToImmutable());
    }

    private Brep? TryMergeHealingVertices(BrepVertexId first, BrepVertexId second, out BrepEdgeId? deletedEdge,
        CancellationToken cancellationToken)
    {
        deletedEdge = null;
        var a = GetVertex(first);
        var b = GetVertex(second);
        var aEdges = new List<BrepEdgeId>();
        var bEdges = new List<BrepEdgeId>();
        for (var i = 0; i < _edges.Length; i++)
        {
            var edge = _edges[i];
            if (ContainsVertex(edge, first))
                aEdges.Add(new(i));
            if (ContainsVertex(edge, second))
                bEdges.Add(new(i));
        }
        var gap = a.Point.OffsetFrom(b.Point).Length;
        var useSecond = bEdges.Count > aEdges.Count;
        var (position, discarded) = useSecond ? (b, a) : (a, b);
        var minimumLength = gap > discarded.Tolerance ? 2 * gap : gap + discarded.Tolerance;
        var tolerance = Math.Max(a.Tolerance, Math.Max(position.Tolerance, minimumLength));
        var aPointShell = FindPointShell(first);
        var bPointShell = FindPointShell(second);
        var dropShell = bPointShell ?? aPointShell;
        var bothAttached = aEdges.Count != 0 && bEdges.Count != 0;
        var aFaces = aEdges.SelectMany(e => GetRadialEdgeUses(e).ToArray()).Select(use => use.Face).ToHashSet();
        var bFaces = bEdges.SelectMany(e => GetRadialEdgeUses(e).ToArray()).Select(use => use.Face).ToHashSet();
        if (bothAttached)
        {
            var common = aEdges.FindIndex(id => ContainsVertex(GetEdge(id), second) && GetRadialEdgeUses(id).Length is 1 or 2);
            if (common >= 0)
            {
                var id = aEdges[common];
                var edge = GetEdge(id);
                if (!TryClassifyMergeEdgeLength(edge, minimumLength, out var shortEdge, cancellationToken))
                    return null;
                if (shortEdge)
                    deletedEdge = id;
            }
            else if (aFaces.Overlaps(bFaces))
                return null;

            if (deletedEdge is null)
            {
                if (!VertexRegions(aEdges, aFaces).Overlaps(VertexRegions(bEdges, bFaces)))
                    return null;
                tolerance = Math.Max(tolerance, gap + b.Tolerance);
            }
        }

        if (!double.IsFinite(tolerance))
            return null;
        var updated = (BrepEdge[])_edges.Clone();
        var replacements = new Dictionary<(BrepLoopId Loop, int Trim), CertifiedReplacementTrim>();
        var target = a with { Point = position.Point, Tolerance = tolerance };
        if (bothAttached && !TryUpdateMergedIntervals(first, second, deletedEdge, ref target, updated, replacements, cancellationToken))
            return null;
        var candidate = BuildLocalHealingTopology(deletedEdge, first, second, target, updated, replacements, cancellationToken, dropShell);
        if (candidate is null)
            return null;
        if (bothAttached && deletedEdge is null)
            candidate = BrepStitcher.JoinShellsAtSharedVertices(candidate, [new(first.Index - (first.Index > second.Index ? 1 : 0))]);
        return candidate.CheckTopology(cancellationToken).Length == 0 ? candidate : null;

        BrepShellId? FindPointShell(BrepVertexId vertex)
        {
            var index = Array.FindIndex(_shells, shell => shell.Vertex == vertex);
            return index < 0 ? null : new(index);
        }

        HashSet<BrepRegionId> VertexRegions(List<BrepEdgeId> edges, HashSet<BrepFaceId> faces)
        {
            var regions = new HashSet<BrepRegionId>();
            var wireIds = edges.ToHashSet();
            foreach (var shell in _shells)
            {
                foreach (var use in shell.Faces)
                    if (faces.Contains(use.Face))
                        regions.Add(shell.Region);
                foreach (var wire in shell.WireEdges)
                    if (wireIds.Contains(wire))
                        regions.Add(shell.Region);
            }
            return regions;
        }
    }

    private static bool ContainsVertex(BrepEdge edge, BrepVertexId vertex) => edge.StartVertex == vertex || edge.EndVertex == vertex;

    private static bool TryClassifyMergeEdgeLength(BrepEdge edge, double limit, out bool shortEdge, CancellationToken cancellationToken)
    {
        shortEdge = false;
        try
        {
            if (edge.Curve is Line3d or LineSegment3d)
            {
                shortEdge = edge.Curve.ApproximateLength(interval: edge.Interval) <= limit;
                return true;
            }
            if (!edge.Curve.TryGetLengthBounds(edge.Interval, Math.Max(limit * 1e-6, 1e-12), out var bounds, cancellationToken))
                return false;
            shortEdge = bounds.Upper <= limit;
            return shortEdge || bounds.Lower > limit;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return false;
        }
    }

    private bool TryUpdateMergedIntervals(BrepVertexId first, BrepVertexId second, BrepEdgeId? deleted, ref BrepVertex target,
        BrepEdge[] edges, Dictionary<(BrepLoopId Loop, int Trim), CertifiedReplacementTrim> trims, CancellationToken token)
    {
        const double parameterResolution = 1e-12;
        var maximumGap = 0d;
        for (var i = 0; i < edges.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            var id = new BrepEdgeId(i);
            var edge = edges[i];
            if (id == deleted || !ContainsVertex(edge, first) && !ContainsVertex(edge, second))
                continue;
            var atStart = edge.StartVertex == first || edge.StartVertex == second;
            var (min, max) = (edge.Interval.Min, edge.Interval.Max);
            var parameter = atStart ? min : max;
            try
            {
                var gap = edge.Curve.Evaluate(parameter, atStart ? SplineKnotSide.Right : SplineKnotSide.Left)
                    .OffsetFrom(target.Point).Length;
                if (gap == 0)
                    continue;
                var foot = edge.Curve is Line3d line ? ReadLineFoot(line, target.Point) :
                    edge.Curve.DropPoint(target.Point, new(DistanceTolerance: target.Tolerance, InitialParameter: parameter)).Solution;
                if (foot is { } hit && hit.Distance < gap && (atStart ? hit.Parameters.Min < max - parameterResolution :
                    hit.Parameters.Min > min + parameterResolution))
                {
                    parameter = hit.Parameters.Min;
                    var interval = atStart ? new ParameterInterval(parameter, max) : new ParameterInterval(min, parameter);
                    if (GetRadialEdgeUses(id).Length != 0)
                    {
                        var spline = BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, interval);
                        if (spline is null || !TryCertifyReplacementTrims(id, spline.Reparameterize(interval), edge.Tolerance,
                            out var replacement, out _, token))
                            return false;
                        foreach (var (location, trim) in replacement)
                            trims.Add(location, trim);
                    }
                    edges[i] = edge with { Interval = interval };
                    gap = hit.Distance;
                }
                maximumGap = Math.Max(maximumGap, gap);
            }
            catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
            {
                return false;
            }
        }
        var tolerance = Math.Max(target.Tolerance, 2 * maximumGap);
        if (!double.IsFinite(tolerance))
            return false;
        target = target with { Tolerance = tolerance };
        return true;

        static CurvePointSolution ReadLineFoot(Line3d line, Point3d point)
        {
            var foot = line.ClosestPointTo(point);
            return new(new(foot.Parameter), foot.Point, foot.Distance);
        }
    }
}
