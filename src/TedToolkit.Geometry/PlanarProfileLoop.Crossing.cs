// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts line and arc self-contact in prism/profile/crossing.rs.

namespace TedToolkit.Geometry;

public sealed partial record PlanarProfileLoop
{
    /// <summary>Checks a closed line and circular-arc loop for crossings or near contacts away from its intended joins.</summary>
    /// <param name="tolerance">The finite positive distance at which a contact counts.</param>
    /// <param name="sideGroups">Optional nonnegative group IDs, one per segment. Consecutive equal nonzero IDs form one side.</param>
    /// <param name="cancellationToken">Cancels the pair search.</param>
    /// <returns>True for an extra contact, false for a clear loop, or null when the loop cannot be analyzed.</returns>
    /// <remarks>Joins are the common endpoints of neighboring sides. At most 8192 segments are supported.</remarks>
    /// <exception cref="ArgumentException">The supplied group count differs from the segment count or a group is negative.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public bool? HasSelfIntersections(double tolerance, ReadOnlySpan<int> sideGroups = default,
        CancellationToken cancellationToken = default)
    {
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        if (!sideGroups.IsEmpty && sideGroups.Length != Segments.Length)
            throw new ArgumentException("Supply one side group per segment.", nameof(sideGroups));
        cancellationToken.ThrowIfCancellationRequested();
        if (Segments.Length > PlanarProfileTopology.MaximumProfileSegments || ReadPieces(this) is not { } pieces || !IsClosed(tolerance))
            return null;

        var sides = new int[pieces.Length];
        var ends = new List<(Point2d Start, Point2d End)>();
        for (var i = 0; i < pieces.Length; i++)
        {
            var group = sideGroups.IsEmpty ? 0 : sideGroups[i];
            if (group < 0)
                throw new ArgumentException("Side groups must be nonnegative.", nameof(sideGroups));
            if (i > 0 && group != 0 && sideGroups[i - 1] == group)
                ends[^1] = (ends[^1].Start, pieces[i].End);
            else
                ends.Add((pieces[i].Start, pieces[i].End));
            sides[i] = ends.Count - 1;
        }

        var bounds = Array.ConvertAll(pieces, piece => piece.GetBounds());
        Span<Point2d> joins = stackalloc Point2d[2];
        Span<Point2d> crossings = stackalloc Point2d[2];
        for (var i = 0; i < pieces.Length - 1; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            for (var j = i + 1; j < pieces.Length; j++)
            {
                var first = sides[i];
                var second = sides[j];
                if (first == second || !CellGridBoundaryIndex.Overlaps(bounds[i], bounds[j], 2 * tolerance))
                    continue;
                var joinCount = 0;
                if (second == first + 1)
                    joins[joinCount++] = ends[first].End;
                if (first == 0 && second == ends.Count - 1)
                    joins[joinCount++] = ends[first].Start;
                var a = pieces[i];
                var b = pieces[j];
                var distinctJoins = joins[..joinCount];
                var count = ReadSelfContactCandidates(a, b, distinctJoins, tolerance, crossings);
                foreach (var point in crossings[..count])
                    if (ContactAwayFromJoin(a, b, point, distinctJoins, tolerance))
                        return true;
                if (ContactAwayFromJoin(a, b, a.Start, distinctJoins, tolerance) ||
                    ContactAwayFromJoin(a, b, a.End, distinctJoins, tolerance) ||
                    ContactAwayFromJoin(a, b, b.Start, distinctJoins, tolerance) ||
                    ContactAwayFromJoin(a, b, b.End, distinctJoins, tolerance))
                    return true;
            }
        }
        return false;
    }

    private static bool ContactAwayFromJoin(CellGridPiece a, CellGridPiece b, Point2d point, ReadOnlySpan<Point2d> joins,
        double tolerance)
    {
        foreach (var join in joins)
            if (point.DistanceTo(join) <= tolerance)
                return false;
        return a.DistanceTo(point) <= tolerance && b.DistanceTo(point) <= tolerance;
    }

    private static int ReadSelfContactCandidates(CellGridPiece a, CellGridPiece b, ReadOnlySpan<Point2d> joins, double tolerance,
        Span<Point2d> hits)
    {
        if (!a.IsArc && !b.IsArc)
        {
            var first = a.End.OffsetFrom(a.Start);
            var second = b.End.OffsetFrom(b.Start);
            return Math.Abs(first.Cross(second)) <= 1e-14 * first.Length * second.Length ? 0 : CarrierCrossings(a, b, hits);
        }

        var shared = SharedJoin(a, b, joins, tolerance);
        if (a.IsArc && b.IsArc)
        {
            var delta = b.Center.OffsetFrom(a.Center);
            var distance = delta.Length;
            if ((distance <= tolerance && Math.Abs(a.Radius - b.Radius) <= tolerance) || UnitDirection(delta) is not { } axis)
                return 0;
            if (shared is { } join)
            {
                // The second root is the reflection of the known join across the line of centers.
                var foot = a.Center.Along(axis, join.OffsetFrom(a.Center).Dot(axis));
                hits[0] = foot.Along(join.OffsetFrom(foot), -1);
                return 1;
            }
            var count = CarrierCrossings(a, b, hits);
            if (count != 0)
                return count;
            hits[0] = a.Center.Along(axis, .5 * (distance + (a.Radius - b.Radius) * ((a.Radius + b.Radius) / distance)));
            return 1;
        }

        var line = a.IsArc ? b : a;
        var arc = a.IsArc ? a : b;
        if (UnitDirection(line.End.OffsetFrom(line.Start)) is not { } direction)
            return 0;
        if (shared is { } known)
        {
            // The two roots on the line are symmetric about the projection of the center.
            var end = known.DistanceTo(line.Start) <= tolerance ? line.Start : line.End;
            hits[0] = end.Along(direction, 2 * arc.Center.OffsetFrom(end).Dot(direction));
            return 1;
        }
        var roots = CarrierCrossings(a, b, hits);
        if (roots != 0)
            return roots;
        hits[0] = line.Start.Along(direction, arc.Center.OffsetFrom(line.Start).Dot(direction));
        return 1;

        static Point2d? SharedJoin(CellGridPiece first, CellGridPiece second, ReadOnlySpan<Point2d> candidates, double distance)
        {
            foreach (var join in candidates)
                if (EndsAt(first, join, distance) && EndsAt(second, join, distance))
                    return join;
            return null;
        }

        static bool EndsAt(CellGridPiece piece, Point2d point, double distance) =>
            piece.Start.DistanceTo(point) <= distance || piece.End.DistanceTo(point) <= distance;
    }
}
