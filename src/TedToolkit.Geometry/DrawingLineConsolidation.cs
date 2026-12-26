// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts cad-geom/src/endpoint_incidence.rs and SolidCraft crates/doc/src/project.rs::merge_family_lines.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>Consolidates straight edges from a family of coplanar faces projected into one sketch plane.</summary>
public static class DrawingLineConsolidation
{
    private const double AngularTolerance = 512 * 2.2204460492503131e-16;

    /// <summary>Removes straight subdivision points shared by exactly two projected edges.</summary>
    /// <param name="pieces">The projected curves of one planar family, in their original order.</param>
    /// <returns>Each run at its first member's position and in that member's direction, with all other pieces in order.</returns>
    /// <remarks>Open curves participate in endpoint incidence. A branch, corner, reversal or direction no longer than
    /// 10⁻⁹ stops the walk. The coincidence tolerance is 512 times machine epsilon times the largest endpoint
    /// distance from the origin, with a minimum scale of one. Each query compares the original endpoints directly.</remarks>
    /// <exception cref="ArgumentException">A piece is null or an endpoint has a nonfinite distance from the origin.</exception>
    public static ImmutableArray<PlanarCurvePiece> MergeFamilyLines(ReadOnlySpan<PlanarCurvePiece> pieces)
    {
        var scale = 1d;
        foreach (var piece in pieces)
        {
            if (piece is null)
                throw new ArgumentException("A projected piece is required.", nameof(pieces));
            if (Endpoints(piece) is { } ends)
                scale = Math.Max(scale, Math.Max(Radius(ends.Start), Radius(ends.End)));
        }
        if (!double.IsFinite(scale))
            throw new ArgumentException("Projected endpoints must have finite distances from the origin.", nameof(pieces));

        var tolerance = scale * AngularTolerance;
        var stations = new EndpointIncidence2(tolerance);
        for (var i = 0; i < pieces.Length; i++)
            if (Endpoints(pieces[i]) is { } ends)
                stations.Add(i, ends.Start, ends.End);

        var used = new bool[pieces.Length];
        var result = ImmutableArray.CreateBuilder<PlanarCurvePiece>();
        for (var i = 0; i < pieces.Length; i++)
        {
            if (used[i])
                continue;
            used[i] = true;
            if (pieces[i] is not PlanarCurvePiece.Segment { Geometry: ProfileLine line })
            {
                result.Add(pieces[i]);
                continue;
            }

            var start = Extend(pieces, used, stations, i, line.Start, line.End);
            var end = Extend(pieces, used, stations, i, line.End, start);
            result.Add(new PlanarCurvePiece.Segment(new ProfileLine(start, end)));
        }
        return result.ToImmutable();

        static double Radius(Point2d point) => double.Hypot(point.X, point.Y);
    }

    private static (Point2d Start, Point2d End)? Endpoints(PlanarCurvePiece piece) => piece switch
    {
        PlanarCurvePiece.Segment { Geometry: { } segment } => (segment.Start, segment.End),
        PlanarCurvePiece.Arc arc => (arc.Start, arc.End),
        PlanarCurvePiece.Spline { IsPeriodic: false } spline when !spline.Controls.IsDefaultOrEmpty =>
            (spline.Controls[0], spline.Controls[^1]),
        _ => null,
    };

    private static Point2d Extend(ReadOnlySpan<PlanarCurvePiece> pieces, bool[] used, EndpointIncidence2 stations,
        int current, Point2d point, Point2d opposite)
    {
        while (stations.DegreeTwo(point) is { } pair)
        {
            var other = pair.First == current ? pair.Second : pair.First;
            if (used[other] || pieces[other] is not PlanarCurvePiece.Segment { Geometry: ProfileLine line })
                break;
            var next = line.Start.IsWithinDistanceOf(point, stations.Tolerance) ? line.End : line.Start;
            if (!Direction(point.OffsetFrom(opposite), out var incoming) ||
                !Direction(next.OffsetFrom(point), out var outgoing) ||
                incoming.Dot(outgoing) <= 0 || Math.Abs(incoming.Cross(outgoing)) > AngularTolerance)
                break;
            used[other] = true;
            current = other;
            point = next;
        }
        return point;

        static bool Direction(Vector2d vector, out Vector2d unit)
        {
            unit = default;
            var length = double.Hypot(vector.X, vector.Y);
            if (length <= 1e-9 || !double.IsFinite(length))
                return false;
            unit = new(vector.X / length, vector.Y / length);
            return true;
        }
    }
}

internal sealed class EndpointIncidence2(double tolerance)
{
    private readonly Dictionary<(long X, long Y), List<(int Edge, Point2d Point)>> _cells = [];

    internal double Tolerance { get; } = tolerance;

    internal void Add(int edge, Point2d start, Point2d end)
    {
        Insert(start);
        Insert(end);

        void Insert(Point2d point)
        {
            var key = Cell(point);
            if (!_cells.TryGetValue(key, out var bucket))
                _cells.Add(key, bucket = []);
            bucket.Add((edge, point));
        }
    }

    internal (int First, int Second)? DegreeTwo(Point2d point)
    {
        var (x, y) = Cell(point);
        int? first = null, second = null;
        for (var dx = -1; dx <= 1; dx++)
            for (var dy = -1; dy <= 1; dy++)
            {
                if (!_cells.TryGetValue((x + dx, y + dy), out var candidates))
                    continue;
                foreach (var (edge, endpoint) in candidates)
                {
                    if (edge == first || edge == second || !point.IsWithinDistanceOf(endpoint, Tolerance))
                        continue;
                    if (first is null)
                        first = edge;
                    else if (second is null)
                        second = edge;
                    else
                        return null;
                }
            }
        return first.HasValue && second.HasValue ? (first.Value, second.Value) : null;
    }

    private (long X, long Y) Cell(Point2d point) => (Index(point.X), Index(point.Y));

    private long Index(double value) =>
        Math.Clamp(long.CreateSaturating(Math.Floor(value / Tolerance)), long.MinValue + 1, long.MaxValue - 1);
}
