// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts cad-geom/src/loop_lines.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>A collinear run of straight profile segments in the loop's original traversal.</summary>
/// <param name="Start">The run's first endpoint.</param>
/// <param name="End">The run's last endpoint.</param>
/// <param name="Away">The unit normal pointing away from the material.</param>
public readonly record struct DrawingStraightRun(Point2d Start, Point2d End, Vector2d Away);

/// <summary>A corner between two adjacent nonparallel straight profile runs.</summary>
/// <param name="Point">The starting point of the outgoing run.</param>
/// <param name="IncomingAway">The incoming run's unit normal away from the material.</param>
/// <param name="OutgoingAway">The outgoing run's unit normal away from the material.</param>
public readonly record struct DrawingLoopCorner(Point2d Point, Vector2d IncomingAway, Vector2d OutgoingAway);

/// <summary>Extracts the exact straight and circular geometry of drawing profiles and their dimension anchors.</summary>
public static class DrawingLoopGeometry
{
    private const double SameWay = 1 - 1e-9;
    private const double Meet = 1e-6;
    private const double MinimumLength = 1e-9;

    /// <summary>Gets straight runs and the corners where consecutive runs change direction.</summary>
    /// <param name="loop">The authored profile in traversal order.</param>
    /// <param name="materialInside">True for an outer loop and false for a hole.</param>
    /// <returns>Runs and corners in the original loop order, with normals pointing away from the material.</returns>
    /// <remarks>Consecutive lines join when their endpoints meet within 10⁻⁶ and their unit directions have a dot
    /// product greater than 1 − 10⁻⁹, including across the loop's start. Curved segments separate runs and do not
    /// contribute straight corners. Lines of length at most 10⁻⁹ are skipped.</remarks>
    /// <exception cref="ArgumentNullException">The loop is null.</exception>
    public static (ImmutableArray<DrawingStraightRun> Runs, ImmutableArray<DrawingLoopCorner> Corners) GetStraightRuns(
        PlanarProfileLoop loop, bool materialInside)
    {
        ArgumentNullException.ThrowIfNull(loop);
        if (loop.Segments.IsEmpty)
            return ([], []);
        var materialLeft = (ReadLocalArea(loop) >= 0) == materialInside;
        List<RunPiece?> pieces = [];
        foreach (var segment in loop.Segments)
        {
            if (segment is not ProfileLine line)
            {
                pieces.Add(null);
                continue;
            }
            if (!TryDirection(line.Start, line.End, out var direction))
                continue;
            if (pieces.Count > 0 && pieces[^1] is { } previous && Distance(previous.End, line.Start) <= Meet &&
                InSameDirection(previous.Direction, direction))
                pieces[^1] = previous with { End = line.End };
            else
                pieces.Add(new RunPiece(line.Start, line.End, direction));
        }
        if (pieces.Count > 1 && pieces[0] is { } first && pieces[^1] is { } last &&
            Distance(last.End, first.Start) <= Meet && InSameDirection(last.Direction, first.Direction))
        {
            pieces.RemoveAt(pieces.Count - 1);
            pieces[0] = first with { Start = last.Start };
        }

        var runs = ImmutableArray.CreateBuilder<DrawingStraightRun>();
        var corners = ImmutableArray.CreateBuilder<DrawingLoopCorner>();
        foreach (var piece in pieces)
            if (piece is { } run)
                runs.Add(new(run.Start, run.End, Away(run.Direction)));
        if (pieces.Count > 1)
            for (var i = 0; i < pieces.Count; i++)
                if (pieces[i] is { } into && pieces[(i + 1) % pieces.Count] is { } next &&
                    Distance(into.End, next.Start) <= Meet && !InSameDirection(into.Direction, next.Direction))
                    corners.Add(new(next.Start, Away(into.Direction), Away(next.Direction)));
        return (runs.ToImmutable(), corners.ToImmutable());

        Vector2d Away(Vector2d direction) => materialLeft ? new(direction.Y, -direction.X) : new(-direction.Y, direction.X);
    }

    /// <summary>Gets the center and radius when every segment belongs to one complete circle.</summary>
    /// <param name="loop">The authored profile.</param>
    /// <param name="circle">The circle formed by the arcs on success.</param>
    /// <returns>True when all segments are arcs with a common center, radius and sweep sign, and their total sweep is a full turn.</returns>
    /// <remarks>Center, radius and total sweep comparisons use strict tolerances of 10⁻⁹.</remarks>
    /// <exception cref="ArgumentNullException">The loop is null.</exception>
    public static bool TryGetCircle(PlanarProfileLoop loop, out (Point2d Center, double Radius) circle)
    {
        ArgumentNullException.ThrowIfNull(loop);
        circle = default;
        if (loop.Segments.IsEmpty || loop.Segments[0] is not ProfileArc first)
            return false;
        var total = 0d;
        foreach (var segment in loop.Segments)
        {
            if (segment is not ProfileArc arc || !(Distance(arc.Center, first.Center) < 1e-9 &&
                Math.Abs(arc.Radius - first.Radius) < 1e-9 &&
                Math.CopySign(1, arc.SweepRadians) == Math.CopySign(1, first.SweepRadians)))
                return false;
            total += arc.SweepRadians;
        }
        if (!(Math.Abs(Math.Abs(total) - Math.Tau) < 1e-9))
            return false;
        circle = (first.Center, first.Radius);
        return true;
    }

    /// <summary>Determines whether two unit directions point the same way within the drawing angle tolerance.</summary>
    /// <param name="first">The first unit direction.</param>
    /// <param name="second">The second unit direction.</param>
    /// <returns>True when their dot product is greater than 1 − 10⁻⁹.</returns>
    public static bool InSameDirection(Vector2d first, Vector2d second) => first.Dot(second) > SameWay;

    /// <summary>Determines whether two straight segments run in the same or opposite directions within the drawing angle tolerance.</summary>
    /// <param name="first">The first segment's endpoints.</param>
    /// <param name="second">The second segment's endpoints.</param>
    /// <returns>True when the absolute dot product of their unit directions is greater than 1 − 10⁻⁹.</returns>
    /// <remarks>A line with length at most 10⁻⁹ or a nonfinite direction is not parallel to another line.</remarks>
    public static bool AreParallel((Point2d Start, Point2d End) first, (Point2d Start, Point2d End) second) =>
        TryDirection(first.Start, first.End, out var a) && TryDirection(second.Start, second.End, out var b) &&
        Math.Abs(a.Dot(b)) > SameWay;

    /// <summary>Projects a point onto the infinite supporting line of a segment.</summary>
    /// <param name="point">The point to project.</param>
    /// <param name="line">The two endpoints defining the line's direction.</param>
    /// <param name="foot">The perpendicular projection on success.</param>
    /// <returns>False when the endpoints have no finite direction longer than 10⁻⁹.</returns>
    public static bool TryGetLineFoot(Point2d point, (Point2d Start, Point2d End) line, out Point2d foot)
    {
        foot = default;
        if (!TryDirection(line.Start, line.End, out var along))
            return false;
        foot = line.Start.Along(along, point.OffsetFrom(line.Start).Dot(along));
        return true;
    }

    /// <summary>Gets two points facing each other on the supporting lines of parallel segments.</summary>
    /// <param name="first">The segment on which the first point must lie.</param>
    /// <param name="second">The segment to project square onto the first.</param>
    /// <param name="facing">The midpoint of their projected overlap on the first line and its foot on the second line.</param>
    /// <returns>False when either line has no finite direction or the directions are not parallel within the drawing tolerance.</returns>
    /// <remarks>When the projected segments do not overlap, the nearer endpoint of the first segment is used.</remarks>
    public static bool TryGetFacing((Point2d Start, Point2d End) first, (Point2d Start, Point2d End) second,
        out (Point2d First, Point2d Second) facing)
    {
        facing = default;
        if (!TryDirection(first.Start, first.End, out var along) ||
            !TryDirection(second.Start, second.End, out var other) || !(Math.Abs(along.Dot(other)) > SameWay))
            return false;
        var length = first.End.OffsetFrom(first.Start).Dot(along);
        var t0 = second.Start.OffsetFrom(first.Start).Dot(along);
        var t1 = second.End.OffsetFrom(first.Start).Dot(along);
        var lower = Math.Max(0, Math.Min(t0, t1));
        var upper = Math.Min(length, Math.Max(t0, t1));
        var t = lower <= upper ? Midpoint(lower, upper) : Math.Max(t0, t1) < 0 ? 0 : length;
        var point = first.Start.Along(along, t);
        facing = (point, second.Start.Along(other, point.OffsetFrom(second.Start).Dot(other)));
        return true;

        static double Midpoint(double low, double high) => double.IsFinite(low + high) ? (low + high) * .5 : low * .5 + high * .5;
    }

    /// <summary>Returns the start, halfway point and endpoint of a full counterclockwise circle beginning on its positive X side.</summary>
    /// <param name="center">The circle center.</param>
    /// <param name="radius">The circle radius.</param>
    /// <returns>The three marked points in traversal order.</returns>
    public static (Point2d Start, Point2d Middle, Point2d End) GetCircleMarks(Point2d center, double radius)
    {
        var arc = new ProfileArc(center, radius, 0, Math.Tau);
        return (arc.Start, arc.PointAtAngle(Math.PI), arc.End);
    }

    private readonly record struct RunPiece(Point2d Start, Point2d End, Vector2d Direction);

    private static bool TryDirection(Point2d start, Point2d end, out Vector2d direction)
    {
        direction = default;
        var delta = end.OffsetFrom(start);
        var length = double.Hypot(delta.X, delta.Y);
        if (!(length > MinimumLength && double.IsFinite(length)))
            return false;
        direction = new(delta.X / length, delta.Y / length);
        return true;
    }

    private static double Distance(Point2d a, Point2d b) => double.Hypot(a.X - b.X, a.Y - b.Y);

    private static double ReadLocalArea(PlanarProfileLoop loop)
    {
        // Winding is measured around the first profile point, as in Loop2Geom::signed_area.
        // The translation avoids cancellation of a small loop far from the world origin.
        var origin = loop.Segments[0].Start;
        var area = 0d;
        foreach (var segment in loop.Segments)
            area += segment switch
            {
                ProfileLine line => .5 * line.Start.OffsetFrom(origin).Cross(line.End.OffsetFrom(origin)),
                ProfileArc arc => ArcArea(arc with { Center = Shift(arc.Center) }),
                ProfileConic conic => ConicArea(conic, origin),
                ProfileBezier bezier => BezierArea(bezier, origin),
                _ => throw new ArgumentException("The profile segment form is unsupported.", nameof(loop)),
            };
        return area;

        Point2d Shift(Point2d point) => new(point.X - origin.X, point.Y - origin.Y);

        static double ArcArea(ProfileArc arc) => .5 * arc.Start.OffsetFrom(default).Cross(arc.End.OffsetFrom(default)) +
            .5 * arc.Radius * arc.Radius * (arc.SweepRadians - Math.Sin(arc.SweepRadians));
    }

    private static double ConicArea(ProfileConic segment, Point2d origin)
    {
        var a = segment.First.OffsetFrom(origin);
        var apex = segment.Apex.OffsetFrom(origin);
        var b = segment.Last.OffsetFrom(origin);
        var w = segment.Weight;
        return IntegrateArea(t =>
        {
            var u = 1 - t;
            var numerator = a * (u * u) + apex * (2 * w * u * t) + b * (t * t);
            var denominator = u * u + 2 * w * u * t + t * t;
            var dn = a * (-2 * u) + apex * (2 * w * (1 - 2 * t)) + b * (2 * t);
            var dd = -2 * u + 2 * w * (1 - 2 * t) + 2 * t;
            return (Divide(numerator, Math.Max(denominator, 1e-300)),
                Divide(dn * denominator - numerator * dd, Math.Max(denominator * denominator, 1e-300)));
        });

        static Vector2d Divide(Vector2d vector, double divisor) => new(vector.X / divisor, vector.Y / divisor);
    }

    private static double BezierArea(ProfileBezier segment, Point2d origin)
    {
        var controls = segment.Controls.Select(point => point.OffsetFrom(origin)).ToArray();
        if (controls.Length == 4)
        {
            var (p0, p1, p2, p3) = (controls[0], controls[1], controls[2], controls[3]);
            return IntegrateArea(t =>
            {
                var u = 1 - t;
                return (p0 * (u * u * u) + p1 * (3 * u * u * t) + p2 * (3 * u * t * t) + p3 * (t * t * t),
                    (p1 - p0) * (3 * u * u) + (p2 - p1) * (6 * u * t) + (p3 - p2) * (3 * t * t));
            });
        }

        var degree = controls.Length - 1;
        var derivatives = new Vector2d[degree];
        for (var i = 0; i < degree; i++)
            derivatives[i] = (controls[i + 1] - controls[i]) * degree;
        return IntegrateArea(t => (ReadPoint(controls, t), ReadPoint(derivatives, t)));

        static Vector2d ReadPoint(ReadOnlySpan<Vector2d> controls, double t)
        {
            Span<Vector2d> work = stackalloc Vector2d[controls.Length];
            controls.CopyTo(work);
            for (var size = work.Length - 1; size > 0; size--)
                for (var i = 0; i < size; i++)
                    work[i] += (work[i + 1] - work[i]) * t;
            return work[0];
        }
    }

    private static double IntegrateArea(Func<double, (Vector2d Point, Vector2d Derivative)> read)
    {
        // Loop2's curved area term is a composite 16 × 5 Gauss–Legendre integral in source order.
        ReadOnlySpan<(double Node, double Weight)> gauss =
        [(.046910077030668, .118463442528095), (.230765344947158, .239314335249683),
            (.5, .284444444444444), (.769234655052842, .239314335249683), (.953089922969332, .118463442528095)];
        var area = 0d;
        for (var piece = 0; piece < 16; piece++)
            foreach (var (node, weight) in gauss)
            {
                var (point, derivative) = read(piece / 16d + node / 16);
                area += weight / 16 * (.5 * point.Cross(derivative));
            }
        return area;
    }
}
