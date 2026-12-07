// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's portable solidcore-ops/src/paper_gaps.rs.

using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>Constructs and clips portable planar segments.</summary>
public static class PlanarSegmentClearanceOperations
{
    /// <summary>Measures the Euclidean length of a planar segment.</summary>
    public static double GetLength(ProfileLineRecord segment) => Read(segment).Length;

    /// <summary>Tests whether the model segment projects to distinct points in the supplied orthonormal frame.</summary>
    public static bool HasDistinctProjectedEndpoints(FrameRecord frame, Coordinate3 start, Coordinate3 end) =>
        PlanarSegmentClearance.HasDistinctProjectedEndpoints(CoordinateConversion.Read(frame.Origin),
            CoordinateConversion.ReadVector(frame.XAxis), CoordinateConversion.ReadVector(frame.YAxis),
            new(CoordinateConversion.Read(start), CoordinateConversion.Read(end)));

    /// <summary>Constructs the horizontal and vertical segments that extend past the specified radius.</summary>
    public static bool TryCreateCenterCross(Coordinate2 center, double radius, double overshoot,
        out (ProfileLineRecord Horizontal, ProfileLineRecord Vertical) cross)
    {
        cross = default;
        if (!PlanarSegmentClearance.TryCreateCenterCross(Read(center), radius, overshoot, out var result))
            return false;
        cross = (Write(result.Horizontal), Write(result.Vertical));
        return true;
    }

    /// <summary>Extends both ends of the segment by the given amount along the original direction.</summary>
    public static bool TryExtend(ProfileLineRecord segment, double overshoot, [NotNullWhen(true)] out ProfileLineRecord? extended)
    {
        extended = null;
        if (!PlanarSegmentClearance.TryExtend(Read(segment), overshoot, out var result))
            return false;
        extended = Write(result);
        return true;
    }

    /// <summary>Removes crossings and convex quadrilateral interiors and returns the remaining parts in traversal order.</summary>
    public static bool TryCut(ProfileLineRecord segment, ReadOnlySpan<ProfileLineRecord> segments,
        ReadOnlySpan<PlanarQuadrilateralRecord> quadrilaterals, double margin, out ImmutableArray<PlanarClearancePieceRecord> pieces)
    {
        pieces = [];
        if (segments.Length > PlanarSegmentClearance.MaximumObstacles - quadrilaterals.Length)
            return false;
        var lines = new PlanarSegment2d[segments.Length];
        for (var i = 0; i < lines.Length; i++)
            lines[i] = Read(segments[i]);
        var obstacles = new PlanarQuadrilateral2d[quadrilaterals.Length];
        for (var i = 0; i < obstacles.Length; i++)
        {
            var q = quadrilaterals[i];
            obstacles[i] = new(Read(q.A), Read(q.B), Read(q.C), Read(q.D));
        }
        if (!PlanarSegmentClearance.TryCut(Read(segment), lines, obstacles, margin, out var remaining))
            return false;
        pieces = [.. remaining.Select(piece => new PlanarClearancePieceRecord(Write(piece.Segment), piece.Distance))];
        return true;
    }

    private static Point2d Read(Coordinate2 point) => new(point.X, point.Y);
    private static PlanarSegment2d Read(ProfileLineRecord line) => new(Read(line.Start), Read(line.End));
    private static ProfileLineRecord Write(PlanarSegment2d line) => new(new(line.Start.X, line.Start.Y), new(line.End.X, line.End.Y));
}
