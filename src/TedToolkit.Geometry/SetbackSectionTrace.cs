// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts section_trace and shoulder in SolidCore's blend/blend_corner/piece.rs.

namespace TedToolkit.Geometry;

internal readonly record struct SetbackSectionTrace(HomogeneousPoint3d[] Controls, double PositionError)
{
    internal static bool TryCreate(SetbackFace face, Vector3d sectionNormal, Point3d start, Point3d end,
        double tolerance, out SetbackSectionTrace trace)
    {
        trace = default;
        var chord = end.OffsetFrom(start);
        if (!(tolerance > 0 && double.IsFinite(tolerance) && start.IsFinite && end.IsFinite && chord.Length > 0) ||
            !sectionNormal.TryNormalizeDirection(out var normal) || Math.Abs(chord.Dot(normal)) > tolerance)
            return false;
        var (startHeight, firstNormal) = face.GetSignedDistance(start);
        var (endHeight, lastNormal) = face.GetSignedDistance(end);
        if (!(Math.Abs(startHeight) <= tolerance && Math.Abs(endHeight) <= tolerance) ||
            !normal.Cross(firstNormal).TryNormalizeDirection(out var firstTangent) ||
            !normal.Cross(lastNormal).TryNormalizeDirection(out var lastTangent))
            return false;

        var firstDeviation = chord.Cross(firstTangent).Length;
        var lastDeviation = chord.Cross(lastTangent).Length;
        var threshold = 1e-3 * tolerance;
        var endpointError = Math.Max(Math.Abs(startHeight), Math.Max(Math.Abs(endHeight), Math.Abs(chord.Dot(normal))));
        HomogeneousPoint3d[] controls;
        double error;
        if (firstDeviation <= threshold && lastDeviation <= threshold)
        {
            controls = [HomogeneousPoint3d.FromCartesian(start), HomogeneousPoint3d.FromCartesian(end)];
            error = Math.Max(firstDeviation, lastDeviation) + Roundoff(controls, 8);
        }
        else
        {
            var cross = firstTangent.Cross(lastTangent);
            var determinant = cross.LengthSquared;
            if (!(determinant > 1e-12))
                return false;
            var middle = start.Along(firstTangent, chord.Cross(lastTangent).Dot(cross) / determinant);
            var center = start.Midpoint(end);
            // The conic midpoint lies on the line from the chord midpoint to
            // the intersection of the two end tangents.
            var shoulder = ReadShoulder(face.Surface, center, middle.OffsetFrom(center));
            if (!shoulder.HasValue)
                return false;
            var weight = shoulder.Value / (1 - shoulder.Value);
            if (!(weight > 0 && double.IsFinite(weight) && middle.IsFinite))
                return false;
            controls = [HomogeneousPoint3d.FromCartesian(start), HomogeneousPoint3d.FromCartesian(middle, weight),
                HomogeneousPoint3d.FromCartesian(end)];
            error = Roundoff(controls, 64);
        }

        trace = new(controls, error + endpointError);
        return double.IsFinite(trace.PositionError);
    }

    private static double? ReadShoulder(ISurface3d support, Point3d center, Vector3d direction)
    {
        switch (support)
        {
            case SphereSurface3d sphere:
                var a = center.OffsetFrom(sphere.Frame.Origin);
                return RootInUnit(direction.LengthSquared, 2 * a.Dot(direction),
                    a.LengthSquared - sphere.Radius * sphere.Radius);
            case CylinderSurface3d cylinder:
                return Revolved(cylinder.Frame, cylinder.Radius, 0, center, direction);
            case ConeSurface3d cone:
                return Revolved(cone.Frame, cone.RadiusAtOrigin, cone.Slope, center, direction);
            default:
                return null;
        }

        static double? Revolved(Frame3d frame, double radius, double slope, Point3d center, Vector3d direction)
        {
            var a = frame.ToLocal(center);
            var d = frame.ToLocal(direction);
            var r = radius + slope * a.Z;
            var dr = slope * d.Z;
            var root = RootInUnit(d.X * d.X + d.Y * d.Y - dr * dr,
                2 * (a.X * d.X + a.Y * d.Y - r * dr), a.X * a.X + a.Y * a.Y - r * r);
            return root is { } parameter && r + parameter * dr > 0 ? parameter : null;
        }
    }

    private static double? RootInUnit(double a, double b, double c)
    {
        if (Math.Abs(a) <= 1e-12 * (Math.Abs(b) + Math.Abs(c)))
        {
            var linear = -c / b;
            return linear is > 0 and < 1 ? linear : null;
        }
        var discriminant = b * b - 4 * a * c;
        if (!(discriminant >= 0))
            return null;
        var q = -.5 * (b + Math.CopySign(Math.Sqrt(discriminant), b));
        if (q == 0)
            return null;
        var first = q / a;
        var second = c / q;
        var firstInside = first is > 0 and < 1;
        var secondInside = second is > 0 and < 1;
        if (firstInside == secondInside)
            return null;
        return firstInside ? first : second;
    }

    private static double Roundoff(ReadOnlySpan<HomogeneousPoint3d> controls, int operations)
    {
        var largest = 0d;
        var least = double.PositiveInfinity;
        foreach (var control in controls)
        {
            largest = Math.Max(largest, control.Numerator.MaximumMagnitude);
            least = Math.Min(least, control.Weight);
        }
        var factor = SetbackBoundaryClearance.RoundingFactor(operations);
        return 3 * SetbackBoundaryClearance.RoundingFactor(operations + 2) * largest / (least * (1 - factor));
    }
}
