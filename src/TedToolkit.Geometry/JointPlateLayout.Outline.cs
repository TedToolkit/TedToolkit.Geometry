// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts cad-geom/src/plate_layout.rs::plate_outline and its circle and member-end calculations.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>A member and the distance from the joint to its plate corner along the member.</summary>
/// <param name="Strip">The planar band occupied by the member.</param>
/// <param name="Reach">The same outward distance at both ends of a through member.</param>
public readonly record struct JointPlateArm(JointPlateStrip Strip, double Reach);

/// <summary>Specifies the edge and corner treatment of a joint plate.</summary>
/// <param name="Arc">Requests one circle for all covered gaps.</param>
/// <param name="Setback">Positive distance to move the outside edges inward before cutting corners.</param>
/// <param name="Cut">Corner treatment applied after setback when its cutback is positive.</param>
public readonly record struct JointPlateOutlineShape(bool Arc, double Setback, JointPlateCornerCut Cut);

/// <summary>Sets the geometric limits for the plate outline.</summary>
/// <param name="MaxReach">An open corner farther from the joint than this plus the widest strip is bridged directly.</param>
/// <param name="ArcTolerance">Every corner must deviate from the fitted radius by strictly less than this distance.</param>
/// <param name="Open">Gaps at least this wide in radians follow the outside edges.</param>
/// <param name="MinGap">Smallest allowed gap between adjacent member directions in radians.</param>
public readonly record struct JointPlateOutlineLimits(double MaxReach, double ArcTolerance, double Open, double MinGap);

/// <summary>Explains why a layout has no plate boundary.</summary>
public enum JointPlateOutlineRefusal
{
    /// <summary>Two ends point closer together than the minimum gap allows.</summary>
    MembersTooClose,
    /// <summary>The outline encloses no positive area before or after clipping and cutting.</summary>
    NoPlate,
}

/// <summary>The resulting joint plate and the treatments that could not be applied in full.</summary>
/// <param name="Boundary">The counterclockwise boundary in the plate plane.</param>
/// <param name="ArcRefused">The requested common circle was replaced with straight edges.</param>
/// <param name="CutbackLimited">The distance available along an edge limited at least one cut.</param>
public sealed record JointPlateOutline(PlanarProfileLoop Boundary, bool ArcRefused, bool CutbackLimited);

public static partial class JointPlateLayout
{
    /// <summary>Draws a plate around member ends at a joint placed at the origin.</summary>
    /// <param name="arms">Members with unit directions. A strip without a start contributes both ends.</param>
    /// <param name="shape">Requested edges, setback and corner cuts.</param>
    /// <param name="limits">Gap thresholds and limits on intersections and circle fitting.</param>
    /// <param name="outline">The boundary and adjustment flags on success.</param>
    /// <param name="refusal">On failure, the first spacing or area check that ruled out a plate.</param>
    /// <returns>True when the members leave a positive-area outline.</returns>
    /// <remarks>Directions are sorted counterclockwise from positive X. Strip offsets stay on their authored
    /// left normal for both ends. A failed circle fit or a missed outside edge restores all straight corners
    /// before the open edges are set back and the corners are cut.</remarks>
    public static bool TryCreateOutline(ReadOnlySpan<JointPlateArm> arms, JointPlateOutlineShape shape,
        JointPlateOutlineLimits limits, [NotNullWhen(true)] out JointPlateOutline? outline,
        out JointPlateOutlineRefusal? refusal)
    {
        outline = null;
        refusal = JointPlateOutlineRefusal.NoPlate;
        var widest = 0d;
        foreach (var arm in arms)
            widest = double.MaxNumber(widest, arm.Strip.Width);

        var rays = ReadPlateRays(arms);
        var n = rays.Length;
        var open = new bool[n];
        for (var i = 0; i < n; i++)
        {
            var span = PlateTurn(rays[(i + 1) % n].Angle - rays[i].Angle);
            if (span < limits.MinGap)
            {
                refusal = JointPlateOutlineRefusal.MembersTooClose;
                return false;
            }
            open[i] = span >= limits.Open;
        }

        var corners = new Point2d[n];
        for (var i = 0; i < n; i++)
            corners[i] = PlateCorner(rays[i], open[(i + n - 1) % n], open[i]);
        var circle = shape.Arc ? SnapPlateCorners(rays, open, corners, limits.ArcTolerance) : null;
        var outside = new List<(Point2d Point, Vector2d Normal)>();
        var segments = new List<PlanarProfileSegment>(n);
        for (var i = 0; i < n; i++)
        {
            var j = (i + 1) % n;
            var a = corners[i];
            var b = corners[j];
            if (open[i])
            {
                var u = rays[i].Direction;
                var v = rays[j].Direction;
                outside.Add((a, new(-u.Y, u.X)));
                outside.Add((b, new(v.Y, -v.X)));
                // A remote intersection would form a spike.
                if (PlateLinesMeet(a, u, b, v) is { } x && x.OffsetFrom(default).Length <= limits.MaxReach + widest)
                {
                    segments.Add(new ProfileLine(a, x));
                    segments.Add(new ProfileLine(x, b));
                    continue;
                }
            }
            else if (circle is { } arc)
            {
                var start = PlateAngleAbout(arc.Center, a);
                var sweep = PlateTurn(PlateAngleAbout(arc.Center, b) - start);
                segments.Add(new ProfileArc(arc.Center, arc.Radius, start, sweep));
                continue;
            }
            segments.Add(new ProfileLine(a, b));
        }

        var boundary = new PlanarProfileLoop([.. segments]);
        if (!(PlateSignedArea(boundary) > 0))
            return false;
        if (shape.Setback > 0)
        {
            foreach (var (point, normal) in outside)
                boundary = ClipHalfPlane(boundary, point.Along(normal, -shape.Setback), normal);
        }
        var limited = false;
        if (shape.Cut.Cutback > 0)
            (boundary, limited) = CutCorners(boundary, shape.Cut);
        if (!(PlateSignedArea(boundary) > 0))
            return false;

        refusal = null;
        outline = new(boundary, shape.Arc && circle is null, limited);
        return true;
    }

    private readonly record struct PlateRay(double Angle, Vector2d Direction, JointPlateArm Arm);

    private static PlateRay[] ReadPlateRays(ReadOnlySpan<JointPlateArm> arms)
    {
        var rays = new List<PlateRay>(arms.Length);
        foreach (var arm in arms)
        {
            rays.Add(Ray(arm.Strip.Direction, arm));
            if (arm.Strip.Start is null)
                rays.Add(Ray(-arm.Strip.Direction, arm));
        }
        return rays.OrderBy(r => r.Angle).ToArray();

        static PlateRay Ray(Vector2d direction, JointPlateArm arm)
        {
            var angle = PlateTurn(DeterministicAtan2.Evaluate(direction.Y, direction.X));
            return new(angle < Math.Tau ? angle : 0, direction, arm);
        }
    }

    private static double PlateTurn(double angle)
    {
        var remainder = angle % Math.Tau;
        return remainder < 0 ? remainder + Math.Tau : remainder;
    }

    private static Point2d PlateCorner(PlateRay ray, bool before, bool after)
    {
        var strip = ray.Arm.Strip;
        var center = ray.Direction * ray.Arm.Reach + new Vector2d(-strip.Direction.Y, strip.Direction.X) * strip.Side;
        var half = .5 * strip.Width;
        var left = new Vector2d(-ray.Direction.Y, ray.Direction.X);
        var point = before ? center - left * half : after ? center + left * half : center;
        return new(point.X, point.Y);
    }

    internal static Point2d? PlateLinesMeet(Point2d a, Vector2d u, Point2d b, Vector2d v)
    {
        var d = u.Cross(v);
        return Math.Abs(d) >= ParallelTolerance ? a.Along(u, b.OffsetFrom(a).Cross(v) / d) : null;
    }

    internal static double PlateAngleAbout(Point2d center, Point2d point) =>
        DeterministicAtan2.Evaluate(point.Y - center.Y, point.X - center.X);

    // Commit all projected corners together. A miss on the last outside edge
    // must leave even the first corner in its original position.
    private static (Point2d Center, double Radius)? SnapPlateCorners(PlateRay[] rays, bool[] open, Point2d[] corners,
        double tolerance)
    {
        if (PlateArcCircle(rays, corners, tolerance) is not { } circle)
            return null;

        var moved = new Point2d[corners.Length];
        for (var i = 0; i < corners.Length; i++)
        {
            var outside = open[(i + corners.Length - 1) % corners.Length] || open[i];
            if (OntoPlateCircle(circle.Center, circle.Radius, corners[i], outside ? rays[i].Direction : null) is not { } point)
                return null;
            moved[i] = point;
        }
        moved.CopyTo(corners, 0);
        return circle;
    }

    private static (Point2d Center, double Radius)? PlateArcCircle(PlateRay[] rays, Point2d[] corners, double tolerance)
    {
        Point2d center;
        double radius;
        double deviation;
        if (corners.Length == 2)
        {
            if (PlateLinesMeet(corners[0], rays[0].Direction, corners[1], rays[1].Direction) is not { } crossing)
                return null;
            center = crossing;
            radius = corners[0].OffsetFrom(center).Length;
            deviation = Math.Abs(radius - corners[1].OffsetFrom(center).Length);
        }
        else if (!FitPlateCircle(corners, out center, out radius, out deviation))
            return null;

        var turn = 0d;
        for (var i = 0; i < corners.Length; i++)
        {
            var start = PlateAngleAbout(center, corners[i]);
            turn += PlateTurn(PlateAngleAbout(center, corners[(i + 1) % corners.Length]) - start);
        }
        return deviation < tolerance && turn <= Math.Tau + 1e-9 ? (center, radius) : null;
    }

    // Kåsa's least-squares circle about the centroid. Keep the column order
    // and relative determinant floor of plate_layout.rs::circle_fit.
    internal static bool FitPlateCircle(ReadOnlySpan<Point2d> points, out Point2d center,
        out double radius, out double deviation)
    {
        center = default;
        radius = deviation = 0;
        if (points.Length < 3)
            return false;

        var sum = default(Vector2d);
        foreach (var point in points)
            sum += point.OffsetFrom(default);
        var mean = default(Point2d).Along(sum, 1d / points.Length);
        double sx = 0, sy = 0, sxx = 0, syy = 0, sxy = 0, sxz = 0, syz = 0, sz = 0;
        foreach (var point in points)
        {
            var p = point.OffsetFrom(mean);
            var z = p.X * p.X + p.Y * p.Y;
            sx += p.X;
            sy += p.Y;
            sxx += p.X * p.X;
            syy += p.Y * p.Y;
            sxy += p.X * p.Y;
            sxz += p.X * z;
            syz += p.Y * z;
            sz += z;
        }

        var a = new Vector3d(sxx, sxy, sx);
        var b = new Vector3d(sxy, syy, sy);
        var c = new Vector3d(sx, sy, points.Length);
        var det = a.Dot(b.Cross(c));
        var trace = sxx + syy;
        if (!(Math.Abs(det) > 1e-12 * (trace * trace) * points.Length))
            return false;

        var d = new Vector3d(-sxz, sxy, sx).Dot(new Vector3d(-syz, syy, sy).Cross(new(-sz, sy, points.Length))) / det;
        var e = new Vector3d(sxx, -sxz, sx).Dot(new Vector3d(sxy, -syz, sy).Cross(new(sx, -sz, points.Length))) / det;
        var f = new Vector3d(sxx, sxy, -sxz).Dot(new Vector3d(sxy, syy, -syz).Cross(new(sx, sy, -sz))) / det;
        radius = Math.Sqrt(double.MaxNumber(.25 * (d * d + e * e) - f, 0));
        center = mean.Along(new(d, e), -.5);
        foreach (var point in points)
            deviation = double.MaxNumber(deviation, Math.Abs(point.OffsetFrom(center).Length - radius));
        return true;
    }

    internal static Point2d? OntoPlateCircle(Point2d center, double radius, Point2d point, Vector2d? direction)
    {
        if (direction is not { } unit)
        {
            var angle = PlateAngleAbout(center, point);
            return center.Along(new(Math.Cos(angle), Math.Sin(angle)), radius);
        }

        var w = point.OffsetFrom(center);
        var b = w.Dot(unit);
        var q = w.Dot(w) - radius * radius;
        var discriminant = b * b - q;
        if (!(discriminant >= 0))
            return null;
        // The smaller crossing parameter is q divided by the other root.
        var far = -b - Math.CopySign(Math.Sqrt(discriminant), b);
        return point.Along(unit, Math.Abs(far) > 0 ? q / far : 0);
    }
}
