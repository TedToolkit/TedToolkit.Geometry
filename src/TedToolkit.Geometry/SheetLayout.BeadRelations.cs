// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the bead footprint and line containment queries in SolidCore's develop/bead.rs. See NOTICE.

namespace TedToolkit.Geometry;

/// <summary>The relation between a bead footprint and a planar comparison outline.</summary>
public enum SheetBeadRelation
{
    /// <summary>The outlines lie apart and neither contains the other.</summary>
    Clear,
    /// <summary>The outlines meet or enter the supplied clearance.</summary>
    Meets,
    /// <summary>The footprint lies inside the comparison outline.</summary>
    Inside,
    /// <summary>The comparison outline lies inside the footprint.</summary>
    Around,
}

public static partial class SheetLayout
{
    private const double BeadOutlineContactTolerance = 1e-9;
    private const double DevelopedBoundaryWitnessTolerance = 1e-6;

    /// <summary>Compares a bead footprint with another outline in its panel's chart.</summary>
    /// <param name="bead">The bead to position against the outline.</param>
    /// <param name="thickness">The positive finite material thickness.</param>
    /// <param name="outline">The comparison loop in the same chart.</param>
    /// <param name="clearance">The nonnegative contact distance. Negative values are treated as zero.</param>
    /// <param name="relation">The relative position of the footprint on success.</param>
    /// <param name="failure">The reason construction or classification was refused.</param>
    /// <returns>True when the two outlines can be classified.</returns>
    public static bool TryClassifyBeadFootprint(SheetBead bead, double thickness, PlanarProfileLoop outline, double clearance,
        out SheetBeadRelation relation, out SheetBeadFailure failure)
    {
        relation = default;
        if (!TryGetBeadFootprint(bead, thickness, out var corners, out failure))
            return false;
        if (!double.IsFinite(clearance))
        {
            failure = new(SheetBeadRefusal.NotFinite);
            return false;
        }
        clearance = Math.Max(0, clearance);
        var footprint = FootprintLoop(corners[0], corners[1], corners[2], corners[3]);
        var tolerance = Math.Max(clearance, BeadOutlineContactTolerance);
        if (footprint.GetPlacement(outline, tolerance) is { } first && outline.GetPlacement(footprint, tolerance) is { } second)
        {
            relation = (first, second) switch
            {
                (PlanarLoopPlacement.Coincident or PlanarLoopPlacement.Crossing, _) or
                (_, PlanarLoopPlacement.Coincident or PlanarLoopPlacement.Crossing) => SheetBeadRelation.Meets,
                (PlanarLoopPlacement.Inside, _) => SheetBeadRelation.Inside,
                (_, PlanarLoopPlacement.Inside) => SheetBeadRelation.Around,
                _ => SheetBeadRelation.Clear,
            };
            return true;
        }
        var delta = bead.End.OffsetFrom(bead.Start);
        var length = double.Hypot(delta.X, delta.Y);
        var along = new Vector2d(delta.X / length, delta.Y / length);
        var across = new Vector2d(along.Y, -along.X);
        var grown = FootprintLoop(Grow(0, -1, -1), Grow(1, 1, -1), Grow(2, 1, 1), Grow(3, -1, 1));
        try
        {
            if (grown.Segments.Any(side => CrossesDevelopedBoundary((ProfileLine)side, outline)))
            {
                relation = SheetBeadRelation.Meets;
                return true;
            }
            if (outline.Contains(grown.Segments[0].Start) is { } footprintInside)
            {
                if (footprintInside)
                {
                    relation = SheetBeadRelation.Inside;
                    return true;
                }
                if (!outline.Segments.IsEmpty && grown.Contains(outline.Segments[0].Start) is { } outlineInside)
                {
                    relation = outlineInside ? SheetBeadRelation.Around : SheetBeadRelation.Clear;
                    return true;
                }
            }
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException)
        {
            // Invalid or nonfinite curves have no resolved planar relation.
        }
        failure = new(SheetBeadRefusal.Undecided);
        return false;

        Point2d Grow(int corner, int x, int y) => corners[corner].Along(across, clearance * x).Along(along, clearance * y);
    }

    /// <summary>Tests whether a straight segment lies entirely in a developed material region.</summary>
    /// <param name="region">The planar material boundary and its holes.</param>
    /// <param name="segment">The straight segment in the same coordinates.</param>
    /// <returns>True if both endpoints lie in material and the segment crosses no boundary, or null if membership is unresolved.</returns>
    public static bool? IsSegmentInSheetRegion(PlanarProfileRegion region, ProfileLine segment)
    {
        var start = Holds(segment.Start);
        if (start is not true)
            return start;
        var end = Holds(segment.End);
        if (end is not true)
            return end;
        try
        {
            return !CrossesDevelopedBoundary(segment, region.Outer) &&
                (region.Holes.IsDefaultOrEmpty || !region.Holes.Any(hole => CrossesDevelopedBoundary(segment, hole)));
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException)
        {
            return null;
        }

        bool? Holds(Point2d point)
        {
            var inside = region.Outer.Contains(point);
            if (inside is not true || region.Holes.IsDefaultOrEmpty)
                return inside;
            foreach (var hole in region.Holes)
            {
                var excluded = hole.Contains(point);
                if (excluded is not false)
                    return excluded is null ? null : false;
            }
            return true;
        }
    }

    private static PlanarProfileLoop FootprintLoop(Point2d a, Point2d b, Point2d c, Point2d d) =>
        new([new ProfileLine(a, b), new ProfileLine(b, c), new ProfileLine(c, d), new ProfileLine(d, a)]);

    private static bool CrossesDevelopedBoundary(ProfileLine line, PlanarProfileLoop loop)
    {
        var direction = line.End.OffsetFrom(line.Start);
        var squaredLength = direction.LengthSquared;
        if (!(squaredLength > 0))
            return false;
        var length = Math.Sqrt(squaredLength);
        foreach (var segment in loop.Segments)
        {
            if (segment is ProfileLine straight)
            {
                var other = straight.End.OffsetFrom(straight.Start);
                var denominator = direction.Cross(other);
                var gap = straight.Start.OffsetFrom(line.Start);
                if (Math.Abs(denominator) > 1e-15 * length * other.Length &&
                    OnSegment(gap.Cross(other) / denominator) && OnSegment(gap.Cross(direction) / denominator))
                    return true;
                continue;
            }
            foreach (var span in segment.BuildSpans())
            {
                // A line through a rational Bézier has a Bernstein polynomial for its weighted signed distance.
                var heights = Array.ConvertAll(span, control => direction.Cross(new Vector2d(
                    control.Numerator.X - line.Start.X * control.Weight, control.Numerator.Y - line.Start.Y * control.Weight)));
                var scale = span.Max(control => Math.Abs(control.Numerator.X) + Math.Abs(control.Numerator.Y));
                var rounding = CertifiedGeometry.Gamma(12) * length * scale;
                if (!Bezier.TryFindBernsteinRoots(heights, rounding, out var parameters))
                    continue;
                foreach (var parameter in parameters)
                {
                    var point = ReadProfileSpanPoint(span, parameter);
                    var station = point.OffsetFrom(line.Start).Dot(direction) / squaredLength;
                    if (OnSegment(station) && point.IsWithinDistanceOf(line.Start.Along(direction, Math.Clamp(station, 0, 1)),
                            DevelopedBoundaryWitnessTolerance))
                        return true;
                }
            }
        }
        return false;

        static bool OnSegment(double parameter) => parameter is >= -1e-9 and <= 1 + 1e-9;
    }

    private static Point2d ReadProfileSpanPoint(HomogeneousPoint2d[] span, double parameter)
    {
        Span<HomogeneousPoint2d> row = stackalloc HomogeneousPoint2d[span.Length];
        span.CopyTo(row);
        for (var end = row.Length - 1; end > 0; end--)
            for (var i = 0; i < end; i++)
            {
                var a = row[i];
                var b = row[i + 1];
                row[i] = new(new(double.Lerp(a.Numerator.X, b.Numerator.X, parameter),
                    double.Lerp(a.Numerator.Y, b.Numerator.Y, parameter)), double.Lerp(a.Weight, b.Weight, parameter));
            }
        return PlanarProfileSegment.Project(row[0]);
    }
}
