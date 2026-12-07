// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts FilletBrep::fillet_brep_pieces_along and fillet_solver/p1/rails.rs::split_rail_along.

using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>A rail segment in the edited body and the edge it follows in the stitched body.</summary>
/// <param name="Rail">The edge ID in the edited body.</param>
/// <param name="StitchedEdge">The corresponding edge ID in the stitched body.</param>
/// <param name="IsStitchedEdgeReversed">Whether the stitched edge travels opposite to the rail.</param>
public readonly record struct BrepStitchedRailPiece(BrepEdgeId Rail, BrepEdgeId StitchedEdge, bool IsStitchedEdgeReversed);

/// <summary>A new snapshot with its blend rail divided where the stitched body divided it.</summary>
/// <param name="Body">The edited snapshot.</param>
/// <param name="Pieces">The correspondence in the original rail's intrinsic parameter order.</param>
public sealed record BrepStitchedRailSplit(Brep Body, ImmutableArray<BrepStitchedRailPiece> Pieces);

public sealed partial class Brep
{
    /// <summary>Splits an open blend rail and its incident trims to match a stitched edge chain.</summary>
    /// <param name="rail">An open rail with two incident faces in this snapshot.</param>
    /// <param name="stitchedBody">The snapshot holding the stitched edge candidates.</param>
    /// <param name="candidates">Candidate edge IDs in any order.</param>
    /// <param name="split">The new snapshot and ordered edge correspondence on success.</param>
    /// <param name="cancellationToken">Cancels comparison and editing.</param>
    /// <returns>True when two or more matching edges cover the rail from end to end.</returns>
    /// <remarks>
    /// A whole-rail match takes precedence. The search compares bounded lines or polynomial splines
    /// using each candidate's own edge tolerance. Spline comparisons use the authored parameter coordinates.
    /// The first piece keeps the rail's ID. Split vertices inherit its tolerance. Both face loops and
    /// authored radial cycles follow the new pieces. UV curves with a matching domain keep their parameter coordinates.
    /// </remarks>
    /// <exception cref="ArgumentNullException">The stitched body is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A rail or candidate ID is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public bool TrySplitBlendRailAtStitchedEdges(BrepEdgeId rail, Brep stitchedBody, ReadOnlySpan<BrepEdgeId> candidates,
        [NotNullWhen(true)] out BrepStitchedRailSplit? split, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(stitchedBody);
        if ((uint)rail.Index >= (uint)_edges.Length)
            throw new ArgumentOutOfRangeException(nameof(rail));
        foreach (var candidate in candidates)
            if ((uint)candidate.Index >= (uint)stitchedBody._edges.Length)
                throw new ArgumentOutOfRangeException(nameof(candidates));

        split = null;
        cancellationToken.ThrowIfCancellationRequested();
        var source = GetEdge(rail);
        var sides = GetRadialEdgeUses(rail);
        if (candidates.Length < 2 || !IsRailInterval(source.Interval) || source.StartVertex is null || source.EndVertex is null ||
            source.StartVertex == source.EndVertex || sides.Length != 2 || sides[0].Face == sides[1].Face ||
            !IsComparableRail(source.Curve))
            return false;

        try
        {
            var matches = FindStitchedRailCoverage(source, stitchedBody, candidates, cancellationToken);
            if (matches is null)
                return false;

            var vertices = new BrepVertex[_vertices.Length + matches.Count - 1];
            _vertices.CopyTo(vertices, 0);
            var cuts = new List<(double Parameter, BrepVertexId Vertex)>(matches.Count - 1);
            for (var i = 0; i < matches.Count - 1; i++)
            {
                var t = matches[i].Interval.Max;
                var point = source.Curve.Evaluate(t);
                if (point.OffsetFrom(source.Curve.Evaluate(t, SplineKnotSide.Left)).Length > Math.Max(Tolerance, source.Tolerance))
                    return false;
                var vertex = new BrepVertexId(_vertices.Length + i);
                vertices[vertex.Index] = new(point) { Tolerance = source.Tolerance };
                cuts.Add((t, vertex));
            }

            var (body, ids) = ApplyBoundarySplits(vertices, new() { [rail] = cuts }, cancellationToken,
                preserveMatchedTrimParameters: true);
            var output = ImmutableArray.CreateBuilder<BrepStitchedRailPiece>(matches.Count);
            var children = ids[rail];
            for (var i = 0; i < children.Length; i++)
                output.Add(new(children[i], matches[i].Edge, matches[i].Reversed));
            split = new(body, output.MoveToImmutable());
            return true;
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    private static List<StitchedRailMatch>? FindStitchedRailCoverage(BrepEdge source, Brep stitched,
        ReadOnlySpan<BrepEdgeId> candidates, CancellationToken cancellationToken)
    {
        var range = source.Interval;
        var a = EdgePoint(source, range.Min);
        var b = EdgePoint(source, range.Max);
        var middle = EdgePoint(source, range.Midpoint);
        var matches = new List<StitchedRailMatch>(candidates.Length);
        foreach (var id in candidates)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var piece = stitched.GetEdge(id);
            var gap = piece.Tolerance;
            if (!IsComparableRail(piece.Curve) || !IsRailInterval(piece.Interval))
                continue;
            var p = EdgePoint(piece, piece.Interval.Min);
            var q = EdgePoint(piece, piece.Interval.Max);
            if (EdgePoint(piece, piece.Interval.Midpoint).OffsetFrom(middle).Length < gap &&
                (Near(a, p, gap) || Near(b, p, gap)) && (Near(a, q, gap) || Near(b, q, gap)))
                return null;

            if (ReadParameter(p, gap) is not { } lo || ReadParameter(q, gap) is not { } hi || lo == hi)
                continue;
            var interval = new ParameterInterval(lo, hi);
            if (FollowsRail(source, interval, piece, lo > hi, gap))
                matches.Add(new(id, interval, lo > hi, gap));
        }

        if (matches.Count < 2)
            return null;
        matches.Sort((first, second) => first.Interval.Min.CompareTo(second.Interval.Min));
        var from = range.Min;
        for (var i = 0; i < matches.Count; i++)
        {
            var match = matches[i];
            var last = i == matches.Count - 1;
            var to = last ? range.Max : match.Interval.Max;
            if (!(from < match.Interval.Max && from < to) ||
                !Near(EdgePoint(source, from), EdgePoint(source, match.Interval.Min), match.Tolerance) ||
                last && !Near(EdgePoint(source, match.Interval.Max), b, match.Tolerance))
                return null;
            matches[i] = match with { Interval = new(from, to) };
            from = to;
        }
        return matches;

        double? ReadParameter(Point3d point, double tolerance)
        {
            var hits = source.Curve.SolvePoint(point, new(SingleResult: true, DistanceLimit: tolerance), range);
            return hits.Length == 1 && !hits[0].IsRange && hits[0].Distance <= tolerance
                ? hits[0].Parameters.Min : null;
        }

        static bool Near(Point3d first, Point3d second, double tolerance) =>
            first.OffsetFrom(second).Length <= tolerance;
    }

    private static bool IsRailInterval(ParameterInterval interval) => interval.Length > 0 && double.IsFinite(interval.Length);

    private static bool IsComparableRail(ICurve3d curve) => curve is Line3d or LineSegment3d or BSplineCurve { Weights.IsEmpty: true };

    private static Point3d EdgePoint(BrepEdge edge, double parameter) =>
        edge.Curve.Evaluate(parameter, parameter == edge.Interval.Max ? SplineKnotSide.Left : SplineKnotSide.Right);

    private static bool FollowsRail(BrepEdge source, ParameterInterval range, BrepEdge piece, bool reversed, double tolerance)
    {
        if (source.Curve is Line3d or LineSegment3d && piece.Curve is Line3d or LineSegment3d)
        {
            var p = EdgePoint(piece, reversed ? piece.Interval.Max : piece.Interval.Min);
            var q = EdgePoint(piece, reversed ? piece.Interval.Min : piece.Interval.Max);
            return WithinDistance(EdgePoint(source, range.Min), p) && WithinDistance(EdgePoint(source, range.Max), q);
        }
        if (!reversed && source.Curve is BSplineCurve a && piece.Curve is BSplineCurve b &&
            Math.Max(range.Min, piece.Interval.Min) < Math.Min(range.Max, piece.Interval.Max))
        {
            try
            {
                return a.GetCertifiedHausdorffBound(b, range, piece.Interval) <= tolerance;
            }
            catch (Exception error) when (error is ArgumentException or ArithmeticException)
            {
                return false;
            }
        }
        return false;

        bool WithinDistance(Point3d first, Point3d second) =>
            first.TryGetDistance(second, out var distance) && distance.Value + distance.ErrorBound <= tolerance;
    }

    private readonly record struct StitchedRailMatch(BrepEdgeId Edge, ParameterInterval Interval, bool Reversed, double Tolerance);
}
