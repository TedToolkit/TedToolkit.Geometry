// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's revolution silhouette equation and chord refinement in hlr/surface.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private static IEnumerable<SilhouetteTrack> TraceToroidalSilhouettes(Point3d origin, Vector3d axis, double major,
        double minor, double phase, Vector3d direction, CancellationToken cancellationToken)
    {
        const double axisTolerance = 1e-12;
        var axial = direction.Dot(axis);
        var inPlane = direction.Subtract(axis.Scale(axial));
        var radial = inPlane.Length;
        if (radial <= axisTolerance)
        {
            if (CreateSilhouetteCircle(origin, axis, major + minor) is { } outer)
                yield return new(outer);
            if (CreateSilhouetteCircle(origin, axis, major - minor) is { } inner)
                yield return new(inner);
            yield break;
        }

        var alongView = inPlane.Divide(radial);
        var acrossView = axis.Cross(alongView);
        if (Math.Abs(axial) <= axisTolerance)
        {
            foreach (var sign in new[] { 1d, -1d })
            {
                if (CreateSilhouetteCircle(origin.Along(axis, sign * minor), axis, major) is { } equator)
                    yield return new(equator);
                var outward = acrossView.Scale(sign);
                var center = origin.Along(outward, major);
                if (Frame3d.TryCreate(center, outward, axis, out var frame))
                    yield return new(new Circle3d(frame, minor));
            }
            yield break;
        }

        // cos(azimuth - view azimuth) = -sin(v) * axial / (cos(v) * radial).
        // Computing the admissible profile intervals directly keeps narrow near-axis branches.
        var halfWidth = Math.Atan2(radial, Math.Abs(axial));
        var first = WrapSilhouetteAngle(phase);
        var last = first + Math.Tau;
        var tolerance = 1e-7 * (1 + major + 3 * minor);
        for (var i = 0; i <= 4; i++)
        {
            var center = i * Math.PI;
            var min = Math.Max(first, center - halfWidth);
            var max = Math.Min(last, center + halfWidth);
            if (max - min <= 1e-14)
                continue;
            foreach (var sign in new[] { 1d, -1d })
            {
                cancellationToken.ThrowIfCancellationRequested();
                yield return TraceBranch(min, max, sign);
            }
        }

        SilhouetteTrack TraceBranch(double min, double max, double sign)
        {
            const int workLimit = 65536;
            var points = new List<Point3d>();
            var deviation = 0d;
            var start = At(min);
            points.Add(start);
            var steps = Math.Max(8, (int)Math.Ceiling((max - min) * 720 / Math.Tau));
            for (var i = 1; i <= steps; i++)
            {
                var a = double.Lerp(min, max, (i - 1d) / steps);
                var b = double.Lerp(min, max, i / (double)steps);
                var end = At(b);
                Refine(a, start, b, end, 0);
                start = end;
            }
            return new(new Polyline3d([.. points]), deviation);

            Point3d At(double v)
            {
                var (sin, cos) = Math.SinCos(v);
                var cosine = Math.Clamp((-sin * axial) / (cos * radial), -1, 1);
                var sine = Math.Sqrt(Math.Max(0, (1 - cosine) * (1 + cosine))) * sign;
                var outward = alongView.Scale(cosine).Add(acrossView.Scale(sine));
                return origin.Along(outward, Math.FusedMultiplyAdd(minor, cos, major)).Along(axis, minor * sin);
            }

            void Refine(double a, Point3d start, double b, Point3d end, int depth)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var mid = double.Lerp(a, b, .5);
                var middle = At(mid);
                var error = new LineSegment3d(start, end).ClosestPointTo(middle).Distance;
                if (error > tolerance && depth < 40 && points.Count < workLimit && mid > a && mid < b)
                {
                    Refine(a, start, mid, middle, depth + 1);
                    Refine(mid, middle, b, end, depth + 1);
                    return;
                }
                deviation = Math.Max(error, deviation);
                points.Add(end);
            }
        }
    }

    private static Circle3d? CreateSilhouetteCircle(Point3d center, Vector3d axis, double radius)
    {
        var first = SilhouettePerpendicular(axis);
        return Frame3d.TryCreate(center, first, axis.Cross(first), out var frame) ? new Circle3d(frame, radius) : null;
    }
}
