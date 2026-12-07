// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts query/section_corners.rs in SolidCore.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>The chord winding and corner measurements of a planar section outline.</summary>
/// <param name="Winding">Twice the oriented area of the polygon through the segment endpoints.</param>
/// <param name="InwardArcs">Whether each segment is a circular arc turning against the winding.</param>
/// <param name="SharpestTurn">The least of each adjacent line pair's cross product times the winding, or positive infinity when no lines are adjacent.</param>
public readonly record struct SectionCornerTurns(double Winding, ImmutableArray<bool> InwardArcs, double SharpestTurn)
{
    /// <summary>Whether the outside outline has an inward arc or a sharp inward turn.</summary>
    public bool IsOpenSection => InwardArcs.Contains(true) || SharpestTurn < -1e-9;
}

/// <summary>A round bar with a finite engagement segment and an infinite cylindrical support.</summary>
/// <param name="Axis">The two endpoints used to test whether the end engages the bar.</param>
/// <param name="Radius">The positive outside radius.</param>
public readonly record struct SectionRoundBar(LineSegment3d Axis, double Radius);

/// <summary>Measures the turns of section outlines and how far sections travel through geometric supports.</summary>
public static class SectionQueries
{
    private const double Parallel = 1e-9;

    /// <summary>Measures the chord winding, inward circular arcs, and sharpest consecutive line turn.</summary>
    /// <param name="outline">A closed planar loop. The closing pair of segments participates in the measure.</param>
    /// <returns>The orientation and the corner measures in outline order.</returns>
    /// <exception cref="ArgumentNullException">The outline is null.</exception>
    public static SectionCornerTurns MeasureCornerTurns(PlanarProfileLoop outline)
    {
        ArgumentNullException.ThrowIfNull(outline);
        var segments = outline.Segments;
        var winding = 0d;
        foreach (var segment in segments)
            winding += segment.Start.OffsetFrom(default).Cross(segment.End.OffsetFrom(default));
        var arcs = ImmutableArray.CreateBuilder<bool>(segments.Length);
        var sharpest = double.PositiveInfinity;
        for (var i = 0; i < segments.Length; i++)
        {
            arcs.Add(segments[i] is ProfileArc arc && arc.SweepRadians * (double.IsNegative(arc.Radius) ? -1 : 1) * winding < 0);
            if (segments[i] is ProfileLine first && segments[(i + 1) % segments.Length] is ProfileLine second)
            {
                var turn = first.End.OffsetFrom(first.Start).Cross(second.End.OffsetFrom(second.Start)) * winding;
                if (!double.IsNaN(turn))
                    sharpest = Math.Min(sharpest, turn);
            }
        }
        return new(winding, arcs.MoveToImmutable(), sharpest);
    }

    /// <summary>Finds the signed exit distance of a line through an infinite rectangular prism.</summary>
    /// <param name="start">The line origin.</param>
    /// <param name="direction">The finite direction of travel.</param>
    /// <param name="rectangle">Four ordered corners of a section perpendicular to the prism axis.</param>
    /// <returns>The signed farther slab exit, or null when the prism has a collapsed side or the line is axial.</returns>
    /// <exception cref="ArgumentException">The direction is nonfinite or too short to normalize.</exception>
    public static double? ExitThroughBox(Point3d start, Vector3d direction, Quadrilateral3d rectangle) =>
        ReadSlabs(rectangle, ReadUnitDirection(direction))?.Exit(start);

    /// <summary>Finds the farthest rectangular-prism exit reached by an end and its section corners and edges.</summary>
    /// <param name="end">The end's reference point.</param>
    /// <param name="direction">The finite direction of travel.</param>
    /// <param name="sections">Rectangles at the end, with corners in boundary order.</param>
    /// <param name="rectangle">The target's rectangular section, with corners in boundary order.</param>
    /// <returns>The farthest signed exit, or null for an axial direction or a collapsed target side.</returns>
    /// <exception cref="ArgumentException">A point or direction is invalid.</exception>
    public static double? ReachThroughBox(Point3d end, Vector3d direction, ReadOnlySpan<Quadrilateral3d> sections, Quadrilateral3d rectangle)
    {
        ValidateSectionPoints(end, sections);
        if (!HasFiniteCorners(rectangle))
            throw new ArgumentException("The target must have finite corners.", nameof(rectangle));
        if (ReadSlabs(rectangle, ReadUnitDirection(direction)) is not { } slabs)
            return null;
        var reach = slabs.Exit(end);
        Span<Point3d> corners = stackalloc Point3d[4];
        foreach (var shape in sections)
        {
            CopyCorners(shape, corners);
            for (var i = 0; i < corners.Length; i++)
            {
                var p = corners[i];
                var q = corners[(i + 1) % corners.Length];
                Take(slabs.Exit(p));
                if (slabs.First is { } first && slabs.Second is { } second)
                {
                    var f0 = first.Exit(p);
                    var f1 = first.Exit(q);
                    var s0 = second.Exit(p);
                    var s1 = second.Exit(q);
                    var at = (s0 - f0) / ((f1 - f0) - (s1 - s0));
                    if (0 < at && at < 1)
                        Take(slabs.Exit(p.Along(q.OffsetFrom(p), at)));
                }
            }
        }
        return reach;

        void Take(double? value)
        {
            if (value is { } exit && double.IsFinite(exit))
                reach = reach is { } prior ? Math.Max(prior, exit) : exit;
        }
    }

    /// <summary>Finds the farther signed exit of a line through the bar's infinite cylinder.</summary>
    /// <param name="start">The finite line origin.</param>
    /// <param name="direction">The finite direction of travel.</param>
    /// <param name="bar">The two finite axis points and positive radius.</param>
    /// <returns>The signed farther root, or null for a miss, a collapsed axis or an effectively axial direction.</returns>
    /// <exception cref="ArgumentException">An input is invalid or the exit distance is nonfinite.</exception>
    public static double? ExitThroughRound(Point3d start, Vector3d direction, SectionRoundBar bar)
    {
        if (!(bar.Radius > 0 && double.IsFinite(bar.Radius)) || !bar.Axis.Start.IsFinite || !bar.Axis.End.IsFinite)
            throw new ArgumentException("The bar must have finite axis points and a finite positive radius.", nameof(bar));
        if (!start.IsFinite)
            throw new ArgumentException("The start point must be finite.", nameof(start));
        var t = ReadUnitDirection(direction);
        if (!bar.Axis.End.OffsetFrom(bar.Axis.Start).TryUnitize(out var axis))
            return null;
        var p = RadialPart(start.OffsetFrom(bar.Axis.Start), axis);
        var c = RadialPart(t, axis);
        var aa = c.LengthSquared;
        if (aa <= Parallel)
            return null;
        var bb = 2 * p.Dot(c);
        var cc = p.LengthSquared - bar.Radius * bar.Radius;
        var discriminant = bb * bb - 4 * aa * cc;
        if (discriminant < 0)
            return null;
        var exit = (-bb + Math.Sqrt(discriminant)) / (2 * aa);
        return double.IsFinite(exit) ? exit : throw new ArgumentException("The exit distance exceeds the finite model range.", nameof(bar));
    }

    /// <summary>Measures the farthest cylinder exit over an end and its rectangular sections.</summary>
    /// <param name="end">The finite reference point used to select engaged bars.</param>
    /// <param name="direction">The finite direction of travel.</param>
    /// <param name="sections">The end's section rectangles with boundary-ordered corners.</param>
    /// <param name="bars">Bars engage when the end is within their radius of the finite axis segment.</param>
    /// <param name="maximum">The finite nonnegative limit on reach.</param>
    /// <returns>The farthest reach between zero and the maximum, or zero when no bar engages.</returns>
    /// <exception cref="ArgumentException">The end, section, direction, or an engaged bar radius is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The maximum is negative or nonfinite.</exception>
    public static double ReachThroughRounds(Point3d end, Vector3d direction, ReadOnlySpan<Quadrilateral3d> sections,
        ReadOnlySpan<SectionRoundBar> bars, double maximum)
    {
        ValidateSectionPoints(end, sections);
        if (!(0 <= maximum && double.IsFinite(maximum)))
            throw new ArgumentOutOfRangeException(nameof(maximum));
        var t = ReadUnitDirection(direction);
        var reach = 0d;
        Span<Point3d> corners = stackalloc Point3d[4];
        Span<double> candidates = stackalloc double[8];
        foreach (var bar in bars)
        {
            var p = end.OffsetFrom(bar.Axis.Start);
            var across = bar.Axis.End.OffsetFrom(bar.Axis.Start);
            var squared = across.LengthSquared;
            var projection = squared > 0 ? Math.Clamp(p.Dot(across) / squared, 0, 1) : 0;
            var gap = end.OffsetFrom(bar.Axis.Start.Along(across, projection)).LengthSquared;
            if (Math.Sqrt(gap) > bar.Radius || double.IsNaN(gap))
                continue;
            if (!(bar.Radius > 0 && double.IsFinite(bar.Radius)))
                throw new ArgumentException("An engaged bar must have a finite positive radius.", nameof(bars));
            if (!across.TryUnitize(out var axis))
                continue;

            var c = RadialPart(t, axis);
            var cc = c.LengthSquared;
            if (cc <= Parallel)
                continue;
            var rr = cc * bar.Radius * bar.Radius;
            Take(RadialPart(p, axis));
            foreach (var shape in sections)
            {
                CopyCorners(shape, corners);
                for (var i = 0; i < corners.Length; i++)
                {
                    var p0 = corners[i];
                    var e = RadialPart(corners[(i + 1) % corners.Length].OffsetFrom(p0), axis);
                    var q0 = RadialPart(p0.OffsetFrom(bar.Axis.Start), axis);
                    var m = c.Cross(q0);
                    var k = c.Cross(e);
                    var beta = c.Dot(e);
                    var kk = k.LengthSquared;
                    var mk = m.Dot(k);
                    var mm = m.LengthSquared;
                    var shapeCoefficient = kk + beta * beta;
                    candidates[0] = 0;
                    candidates[1] = 1;
                    var count = AppendQuadraticCandidates(candidates, 2, kk * shapeCoefficient,
                        2 * mk * shapeCoefficient, mk * mk - beta * beta * (rr - mm));
                    count = AppendQuadraticCandidates(candidates, count, kk, 2 * mk, mm - rr);
                    foreach (var u in candidates[..count])
                        if (0 <= u && u <= 1)
                            Take(q0.Add(e.Scale(u)));
                }
            }

            void Take(Vector3d q)
            {
                var d = rr - c.Cross(q).LengthSquared;
                if (d >= 0)
                {
                    var exit = (-c.Dot(q) + Math.Sqrt(d)) / cc;
                    if (double.IsFinite(exit))
                        reach = Math.Max(reach, exit);
                }
            }
        }
        return Math.Min(reach, maximum);
    }

    /// <summary>Constructs two perpendicular unit axes whose cross product points along a direction.</summary>
    /// <param name="direction">The reference normal.</param>
    /// <returns>The ordered axes in the section plane.</returns>
    /// <exception cref="ArgumentException">The direction cannot define a finite orthonormal frame.</exception>
    public static (Vector3d X, Vector3d Y) GetSquareAxes(Vector3d direction) =>
        Frame3d.TryCreateAxes(direction, null, out _, out var x, out var y) ? (x, y) :
            throw new ArgumentException("The direction must define a section plane.", nameof(direction));

    private static Vector3d ReadUnitDirection(Vector3d direction)
    {
        var squared = direction.LengthSquared;
        if (!direction.IsFinite || squared < 1e-24)
            throw new ArgumentException("A finite direction at least 1e-12 long is required.", nameof(direction));
        return Math.Abs(squared - 1) > 1e-24 ? direction.Divide(Math.Sqrt(squared)) : direction;
    }

    private static Vector3d RadialPart(Vector3d vector, Vector3d axis) => vector.Subtract(axis.Scale(vector.Dot(axis)));

    private static int AppendQuadraticCandidates(Span<double> candidates, int count, double a, double b, double c)
    {
        if (Math.Abs(a) <= 1e-300)
            return count;
        candidates[count++] = -b / (2 * a);
        var discriminant = b * b - 4 * a * c;
        if (discriminant >= 0)
        {
            var r = Math.Sqrt(discriminant);
            candidates[count++] = (-b - r) / (2 * a);
            candidates[count++] = (-b + r) / (2 * a);
        }
        return count;
    }

    private static void ValidateSectionPoints(Point3d end, ReadOnlySpan<Quadrilateral3d> sections)
    {
        if (!end.IsFinite)
            throw new ArgumentException("The reference point must be finite.", nameof(end));
        foreach (var section in sections)
            if (!HasFiniteCorners(section))
                throw new ArgumentException("All section corners must be finite.", nameof(sections));
    }

    private static bool HasFiniteCorners(Quadrilateral3d section) =>
        section.BottomLeft.IsFinite && section.BottomRight.IsFinite && section.TopRight.IsFinite && section.TopLeft.IsFinite;

    private static void CopyCorners(Quadrilateral3d section, Span<Point3d> corners) =>
        (corners[0], corners[1], corners[2], corners[3]) = section;

    private static SectionSlabs? ReadSlabs(Quadrilateral3d shape, Vector3d direction)
    {
        var a = shape.BottomLeft;
        if (!shape.BottomRight.OffsetFrom(a).TryUnitize(out var u) || !shape.TopLeft.OffsetFrom(a).TryUnitize(out var v))
            return null;
        var x = direction.Dot(u);
        var y = direction.Dot(v);
        return new(Math.Abs(x) > Parallel ? new(a, shape.BottomRight, u, x) : null,
            Math.Abs(y) > Parallel ? new(a, shape.TopLeft, v, y) : null);
    }

    private readonly record struct SectionSlab(Point3d First, Point3d Second, Vector3d Normal, double Speed)
    {
        internal double Exit(Point3d p) => Math.Max(First.OffsetFrom(p).Dot(Normal) / Speed, Second.OffsetFrom(p).Dot(Normal) / Speed);
    }

    private readonly record struct SectionSlabs(SectionSlab? First, SectionSlab? Second)
    {
        internal double? Exit(Point3d p) => First is { } a && Second is { } b ? Math.Min(a.Exit(p), b.Exit(p)) :
            First?.Exit(p) ?? Second?.Exit(p);
    }
}
