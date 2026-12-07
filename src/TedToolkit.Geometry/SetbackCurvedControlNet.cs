// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts net_monotone and net_contained in SolidCore's blend/blend_setback/curved.rs.

namespace TedToolkit.Geometry;

internal static class SetbackCurvedControlNet
{
    private const double TurnLimit = 170 * Math.PI / 180;
    private const double Epsilon = SetbackQuadraticProgram.MachineEpsilon;

    internal static bool Certify(SetbackBezierNet net, ReadOnlySpan<SetbackFace> faces, bool convex, double tolerance,
        SetbackCurvedRounding rounding)
    {
        var points = new Point3d[net.Controls.Length];
        for (var i = 0; i < points.Length; i++)
            if (!(net.Controls[i].Weight > 0) || !net.Controls[i].TryGetCartesianPoint(out points[i]))
                return false;
        var width = net.DegreeV + 1;
        var height = net.DegreeU + 1;
        for (var i = 0; i < height; i++)
            if (!IsMonotone(points, i * width, width, 1, rounding))
                return false;
        for (var j = 0; j < width; j++)
            if (!IsMonotone(points, j, height, width, rounding))
                return false;

        var bounds = new Bounds3d(points[0]);
        foreach (var point in points.AsSpan(1))
            bounds = bounds.Include(point);
        var diagonalSquared = bounds.Size.LengthSquared;
        var side = convex ? 1 : -1;
        foreach (var face in faces)
        {
            var (origin, radius, curvature) = ReadSupport(face, points);
            if (!double.IsFinite(curvature))
                return false;
            var allowed = tolerance + .5 * curvature * diagonalSquared;
            foreach (var point in points)
            {
                var distance = side * face.GetSignedDistance(point).Distance;
                var error = rounding.Margin ? 16 * Epsilon * (point.OffsetFrom(origin).Length + radius + rounding.WorldDistance) : 0;
                if (!(distance + error <= allowed))
                    return false;
            }
        }
        return true;
    }

    private static bool IsMonotone(Point3d[] points, int first, int count, int step, SetbackCurvedRounding rounding)
    {
        if (count < 3)
            return true;
        var scale = rounding.WorldDistance;
        if (rounding.Margin)
            for (var i = 0; i < count; i++)
                scale = Math.Max(scale, points[first + i * step].OffsetFrom(default).Length + rounding.WorldDistance);
        var previous = points[first + step].OffsetFrom(points[first]);
        for (var i = 2; i < count; i++)
        {
            var index = first + i * step;
            var current = points[index].OffsetFrom(points[index - step]);
            var a = previous.LengthSquared;
            var b = current.LengthSquared;
            if (a >= 1e-24 && b >= 1e-24 && previous.AngleTo(current) > TurnLimit)
                return false;
            if (rounding.Margin && a > 0 && b > 0)
            {
                var slack = 4 * Epsilon * (scale / Math.Sqrt(a) + scale / Math.Sqrt(b));
                if (previous.AngleTo(current) + slack > TurnLimit)
                    return false;
            }
            previous = current;
        }
        return true;
    }

    private static (Point3d Origin, double Radius, double Curvature) ReadSupport(SetbackFace face, ReadOnlySpan<Point3d> points)
    {
        switch (face.Surface)
        {
            case PlanarSurface3d plane:
                return (plane.Origin, 0, 0);
            case CylinderSurface3d cylinder:
                return (cylinder.Frame.Origin, cylinder.Radius, 1 / cylinder.Radius);
            case SphereSurface3d sphere:
                return (sphere.Frame.Origin, sphere.Radius, 1 / sphere.Radius);
            case ConeSurface3d cone:
                var origin = cone.Frame.Origin;
                var axis = cone.Frame.ZAxis;
                var leastHeight = double.PositiveInfinity;
                foreach (var point in points)
                    leastHeight = Math.Min(leastHeight, point.OffsetFrom(origin).Dot(axis));
                var radius = cone.RadiusAtOrigin + cone.Slope * leastHeight;
                return (origin, cone.RadiusAtOrigin, radius > 0 ? 1 / (radius * Math.Sqrt(1 + cone.Slope * cone.Slope)) : double.NaN);
            default:
                throw new InvalidOperationException("The setback support is not a supported quadric.");
        }
    }
}
