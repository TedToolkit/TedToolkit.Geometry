// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the station sampling and open-section alignment in sweep/section_blend.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>The endpoints of an ordered, open section.</summary>
public readonly record struct SectionBlendEnds(Point3d Start, Point3d End);

/// <summary>Builds station frames and compares the direction of open sections.</summary>
public static class SectionBlendFrames
{
    /// <summary>Samples equally spaced stations along a polyline section, including both endpoints.</summary>
    /// <param name="points">The ordered points. Repeated points add zero length.</param>
    /// <param name="leave">The finite direction retained in each frame.</param>
    /// <param name="stations">Two through 257 stations.</param>
    /// <returns>Positions with the requested direction and zero curvature and curvature change.</returns>
    /// <exception cref="ArgumentException">The polyline has no finite positive length or a component is nonfinite.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The station count is invalid.</exception>
    public static ImmutableArray<SectionBlendFrame> SamplePolyline(ReadOnlySpan<Point3d> points, Vector3d leave, int stations)
    {
        if (stations is < 2 or > SectionBlendDefinition.MaximumStations)
            throw new ArgumentOutOfRangeException(nameof(stations));
        if (!leave.IsFinite)
            throw new ArgumentException("The leave direction must be finite.", nameof(leave));
        if (points.Length < 2 || !points[0].IsFinite)
            throw new ArgumentException("Supply two or more finite points.", nameof(points));
        var lengths = new double[points.Length - 1];
        var total = 0d;
        for (var i = 0; i < lengths.Length; i++)
        {
            if (!points[i + 1].IsFinite)
                throw new ArgumentException("The polyline points must be finite.", nameof(points));
            lengths[i] = points[i + 1].OffsetFrom(points[i]).Length;
            total += lengths[i];
        }
        if (!(total > 0 && double.IsFinite(total)))
            throw new ArgumentException("The polyline requires finite positive length.", nameof(points));

        var result = ImmutableArray.CreateBuilder<SectionBlendFrame>(stations);
        result.Add(new(points[0], leave));
        var walked = 0d;
        var segment = 0;
        for (var i = 1; i < stations - 1; i++)
        {
            var distance = total * (i / (stations - 1d));
            while (segment < lengths.Length - 1 && walked + lengths[segment] < distance)
                walked += lengths[segment++];
            var length = lengths[segment];
            var fraction = length > 0 ? Math.Clamp((distance - walked) / length, 0, 1) : 0;
            var point = points[segment].Along(points[segment + 1].OffsetFrom(points[segment]), fraction);
            result.Add(new(point, leave));
        }
        result.Add(new(points[^1], leave));
        return result.MoveToImmutable();
    }

    /// <summary>Finds the open sections whose station order should reverse before building a blend.</summary>
    /// <param name="sections">The start and end of each section in blend order.</param>
    /// <param name="tolerance">The finite nonnegative distance below which endpoints describe a closed section.</param>
    /// <returns>One decision per section. Each decision uses the preceding section's resolved orientation. Ties keep the order.</returns>
    /// <exception cref="ArgumentException">An endpoint is nonfinite.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is invalid.</exception>
    /// <exception cref="NotSupportedException">A section is closed within the tolerance.</exception>
    public static ImmutableArray<bool> GetOpenSectionReversals(ReadOnlySpan<SectionBlendEnds> sections,
        double tolerance = Brep.DefaultTolerance)
    {
        if (!(tolerance >= 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        var result = ImmutableArray.CreateBuilder<bool>(sections.Length);
        SectionBlendEnds? previous = null;
        foreach (var next in sections)
        {
            if (!next.Start.IsFinite || !next.End.IsFinite)
                throw new ArgumentException("Section endpoints must be finite.", nameof(sections));
            if (next.Start.OffsetFrom(next.End).Length <= tolerance)
                throw new NotSupportedException("A closed section requires winding and seam matching.");
            var reverse = previous is { } before &&
                next.Start.OffsetFrom(before.Start).Length + next.End.OffsetFrom(before.End).Length >
                next.Start.OffsetFrom(before.End).Length + next.End.OffsetFrom(before.Start).Length;
            result.Add(reverse);
            previous = reverse ? new(next.End, next.Start) : next;
        }
        return result.MoveToImmutable();
    }
}
