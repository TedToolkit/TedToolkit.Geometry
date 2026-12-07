// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the line and arc profile offsets in SolidCore's develop/contour.rs. See NOTICE.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>A refusal to offset a drawn contour flange profile.</summary>
public enum SheetContourOffsetRefusal
{
    /// <summary>The offset was constructed.</summary>
    None,
    /// <summary>A profile segment has no usable direction.</summary>
    ZeroLength,
    /// <summary>Two neighbouring lines reverse direction at their common endpoint.</summary>
    TurnsBack,
    /// <summary>The shifted supports have no crossing at the corner.</summary>
    CornersMiss,
    /// <summary>The shifted corners leave insufficient forward length on a line.</summary>
    LineTooShort,
    /// <summary>The shifted arc radius cannot leave the required material thickness.</summary>
    RadiusTooSmall,
    /// <summary>The shifted corners leave insufficient sweep in the arc's direction.</summary>
    ArcTooShort,
}

public static partial class SheetLayout
{
    /// <summary>Offsets adjoining lines and circular arcs through a contour flange profile.</summary>
    /// <param name="segments">The contour in traversal order, with successive endpoints at the same corners.</param>
    /// <param name="depth">The signed distance away from the material, in model units.</param>
    /// <param name="thickness">The sheet thickness used to check inward material around circular arcs.</param>
    /// <param name="materialOnLeft">True when the material is to the left of the directed profile.</param>
    /// <param name="smoothAngle">The largest turn in radians for a joint to move on the common normal.</param>
    /// <param name="closed">Whether the last segment also meets the first at a corner.</param>
    /// <param name="shifted">The shifted segments on success. Free-form segments are retained.</param>
    /// <param name="refusal">The construction failure, or <see cref="SheetContourOffsetRefusal.None"/>.</param>
    /// <returns>True when the adjacent offset segments can be joined.</returns>
    /// <remarks>Checks neighbouring corners. The caller may check the completed profile for global intersections.</remarks>
    public static bool TryOffsetContour(ReadOnlySpan<PlanarProfileSegment> segments, double depth, double thickness,
        bool materialOnLeft, double smoothAngle, bool closed, out ImmutableArray<PlanarProfileSegment> shifted,
        out SheetContourOffsetRefusal refusal)
    {
        shifted = [];
        refusal = SheetContourOffsetRefusal.None;
        if (depth == 0)
        {
            shifted = [.. segments];
            return true;
        }
        if (segments.IsEmpty)
        {
            refusal = SheetContourOffsetRefusal.ZeroLength;
            return false;
        }
        var points = new Point2d[segments.Length + 1];
        var sharp = new bool[points.Length];
        var side = materialOnLeft ? -1 : 1;
        if (closed)
        {
            refusal = OffsetContourCorner(segments[^1], segments[0], depth, side, smoothAngle, out points[0], out sharp[0]);
            if (refusal != SheetContourOffsetRefusal.None)
                return false;
            points[^1] = points[0];
            sharp[^1] = sharp[0];
        }
        else
        {
            points[0] = segments[0].Start.Along(NormalOf(ContourTangent(segments[0], false), side), depth);
            points[^1] = segments[^1].End.Along(NormalOf(ContourTangent(segments[^1], true), side), depth);
        }
        for (var i = 1; i < segments.Length; i++)
        {
            refusal = OffsetContourCorner(segments[i - 1], segments[i], depth, side, smoothAngle, out points[i], out sharp[i]);
            if (refusal != SheetContourOffsetRefusal.None)
                return false;
        }
        var result = ImmutableArray.CreateBuilder<PlanarProfileSegment>(segments.Length);
        for (var i = 0; i < segments.Length; i++)
        {
            var segment = segments[i];
            if (segment is ProfileLine line)
            {
                if (!TryFlatDirection(line.End.OffsetFrom(line.Start), out var direction))
                {
                    refusal = SheetContourOffsetRefusal.ZeroLength;
                    return false;
                }
                if (!(points[i + 1].OffsetFrom(points[i]).Dot(direction) > 1e-9))
                {
                    refusal = SheetContourOffsetRefusal.LineTooShort;
                    return false;
                }
                result.Add(new ProfileLine(points[i], points[i + 1]));
            }
            else if (segment is ProfileArc arc)
            {
                var (inward, radius) = OffsetContourRadius(arc, depth, side);
                if (!double.IsFinite(radius) || !(radius - (inward ? thickness : 0) > 1e-9))
                {
                    refusal = SheetContourOffsetRefusal.RadiusTooSmall;
                    return false;
                }
                var authoredEnd = arc.StartAngleRadians + arc.SweepRadians;
                var begin = sharp[i] ? LocalAngle(points[i], arc.Center) : arc.StartAngleRadians;
                var end = sharp[i + 1] ? LocalAngle(points[i + 1], arc.Center) : authoredEnd;
                var angle = arc.SweepRadians + PrincipalTurn(end - authoredEnd) - PrincipalTurn(begin - arc.StartAngleRadians);
                if (!double.IsFinite(angle) || Math.Sign(angle) != Math.Sign(arc.SweepRadians) || Math.Abs(angle) <= 1e-9)
                {
                    refusal = SheetContourOffsetRefusal.ArcTooShort;
                    return false;
                }
                result.Add(arc with { Radius = radius, StartAngleRadians = begin, SweepRadians = angle });
            }
            else
                result.Add(segment);
        }
        shifted = result.MoveToImmutable();
        return true;

        static double PrincipalTurn(double angle) => angle - Math.Tau * Math.Round(angle / Math.Tau, MidpointRounding.AwayFromZero);

        static double LocalAngle(Point2d point, Point2d center) => Math.Atan2(point.Y - center.Y, point.X - center.X);
    }

    private static SheetContourOffsetRefusal OffsetContourCorner(PlanarProfileSegment a, PlanarProfileSegment b,
        double depth, int side, double smoothAngle, out Point2d point, out bool sharp)
    {
        point = default;
        sharp = false;
        var d = ContourTangent(a, true);
        var e = ContourTangent(b, false);
        if (d == default || e == default)
            return SheetContourOffsetRefusal.ZeroLength;
        var n = NormalOf(d, side);
        var m = NormalOf(e, side);
        var corner = a.End;
        var turn = Math.Atan2(Math.Abs(d.Cross(e)), d.Dot(e));
        if (turn <= smoothAngle)
        {
            point = corner.Along(n, depth);
            return SheetContourOffsetRefusal.None;
        }
        if (a is ProfileLine && b is ProfileLine)
        {
            var meet = 1 + n.Dot(m);
            if (!(meet > 1e-9))
                return SheetContourOffsetRefusal.TurnsBack;
            point = corner.Along(n + m, depth / meet);
            return SheetContourOffsetRefusal.None;
        }
        var nearA = corner.Along(n, depth);
        var nearB = corner.Along(m, depth);
        var crossing = ContourCrossing(a, d * side, nearA, b, e * side, nearB, corner, depth, side);
        if (crossing is not { } found)
            return SheetContourOffsetRefusal.CornersMiss;
        point = found;
        sharp = true;
        return SheetContourOffsetRefusal.None;
    }

    private static Vector2d ContourTangent(PlanarProfileSegment profile, bool atEnd)
    {
        if (profile is ProfileArc arc)
        {
            var sweep = arc.SweepRadians;
            var angle = arc.StartAngleRadians + (atEnd ? sweep : 0);
            if (!double.IsFinite(angle))
                return default;
            var (sin, cos) = Math.SinCos(angle);
            return new Vector2d(-sin, cos) * Math.Sign(sweep);
        }
        if (profile is ProfileBezier bezier)
        {
            var points = bezier.Controls;
            var tip = atEnd ? points[^1] : points[0];
            for (var i = 1; i < points.Length; i++)
            {
                var delta = atEnd ? tip.OffsetFrom(points[points.Length - i - 1]) : points[i].OffsetFrom(tip);
                if (TryFlatDirection(delta, out var direction))
                    return direction;
            }
            return new(1, 0);
        }
        if (profile is ProfileConic conic)
        {
            var delta = atEnd ? conic.End.OffsetFrom(conic.Apex) : conic.Apex.OffsetFrom(conic.Start);
            if (TryFlatDirection(delta, out var direction))
                return direction;
        }
        return TryFlatDirection(profile.End.OffsetFrom(profile.Start), out var fallback) ? fallback : new(1, 0);
    }

    private static Vector2d NormalOf(Vector2d tangent, int side) => new(-tangent.Y * side, tangent.X * side);

    private static (bool Inward, double Radius) OffsetContourRadius(ProfileArc arc, double depth, int side)
    {
        var inward = (arc.SweepRadians < 0) != (side < 0);
        return (inward, arc.Radius + (inward ? depth : -depth));
    }

    private static Point2d? ContourCrossing(PlanarProfileSegment a, Vector2d d, Point2d p, PlanarProfileSegment b, Vector2d e,
        Point2d q, Point2d corner, double depth, int side)
    {
        if (a is ProfileArc first && b is ProfileArc second)
        {
            var r = OffsetContourRadius(first, depth, side).Radius;
            var s = OffsetContourRadius(second, depth, side).Radius;
            var separation = second.Center.OffsetFrom(first.Center);
            var squared = separation.LengthSquared;
            if (!(squared > 0))
                return null;
            var length = Math.Sqrt(squared);
            var along = (squared + r * r - s * s) / (2 * length);
            var height = r * r - along * along;
            if (!(height >= 0))
                return null;
            var axis = separation * (1 / length);
            var midpoint = first.Center.Along(axis, along);
            var across = new Vector2d(-axis.Y, axis.X);
            var root = Math.Sqrt(height);
            return Nearest(midpoint.Along(across, root), midpoint.Along(across, -root), corner);
        }
        if (a is ProfileArc || b is ProfileArc)
        {
            var arc = a is ProfileArc left ? left : (ProfileArc)b;
            var origin = a is ProfileArc ? q : p;
            var direction = a is ProfileArc ? e : d;
            var radius = OffsetContourRadius(arc, depth, side).Radius;
            var delta = origin.OffsetFrom(arc.Center);
            var halfB = direction.Dot(delta);
            var discriminant = halfB * halfB - (delta.LengthSquared - radius * radius);
            if (!(discriminant >= 0))
                return null;
            var root = Math.Sqrt(discriminant);
            return Nearest(origin.Along(direction, -halfB - root), origin.Along(direction, -halfB + root), corner);
        }
        var determinant = d.Cross(e);
        return Math.Abs(determinant) > 1e-12 ? p.Along(d, q.OffsetFrom(p).Cross(e) / determinant) : null;

        static Point2d Nearest(Point2d first, Point2d second, Point2d target) =>
            second.DistanceTo(target) < first.DistanceTo(target) ? second : first;
    }
}
