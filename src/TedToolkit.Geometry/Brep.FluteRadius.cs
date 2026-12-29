// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Certifies cylinder contact for the axial twists in solidcore-ops/tests/controlled_sweep.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private static bool FluteFollowsCylinder(BSplineCurve track, Frame3d axis, double radius, double limit,
        CancellationToken token)
    {
        token.ThrowIfCancellationRequested();
        if (track.Degree != 3 || !track.Weights.IsEmpty || track.ControlPoints.Length > 513 ||
            !axis.Origin.IsFinite || axis.CheckAxes() != FrameAxisIssues.None ||
            !(limit > 0 && radius > limit && double.IsFinite(radius)))
            return false;
        var scale = Math.Max(radius, axis.Origin.MaximumMagnitude);
        foreach (var point in track.ControlPoints)
            scale = Math.Max(scale, point.MaximumMagnitude);
        if (!(CertifiedGeometry.Gamma(32) * scale < limit))
            return false;

        // Compare |(P - O) x Z|² with the two squared radii times |Z|². Only the
        // inward ends of the rounded threshold intervals are safe for acceptance.
        var origin = new RoundedVector3d(axis.Origin);
        var direction = new RoundedVector3d(axis.ZAxis);
        var norm = direction.LengthSquared();
        var inner = ((Interval)radius - limit).Square() * norm;
        var outer = ((Interval)radius + limit).Square() * norm;
        if (!inner.IsFinite || !outer.IsFinite || !(inner.Low > 0 && inner.High < outer.Low))
            return false;

        // Extract each cubic with interval knot arithmetic before forming the
        // degree-six Bernstein product. Each side of a repeated knot is included.
        var source = CertifiedCurveSegments.ReadCartesianControls(track);
        var knots = track.Knots;
        Span<double> arguments = stackalloc double[3];
        Span<RoundedSplineControl> work = stackalloc RoundedSplineControl[4];
        Span<Interval> x = stackalloc Interval[4];
        Span<Interval> y = stackalloc Interval[4];
        Span<Interval> z = stackalloc Interval[4];
        var seen = false;
        for (var i = 3; i < source.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            if (knots[i] == knots[i + 1])
                continue;
            var net = CertifiedCurveSegments.ExtractSpan(source, knots, i, knots[i], knots[i + 1], arguments, work);
            for (var j = 0; j < net.Length; j++)
            {
                var radial = (net[j].Project() - origin).Cross(direction);
                if (!radial.IsFinite)
                    return false;
                x[j] = radial.X;
                y[j] = radial.Y;
                z[j] = radial.Z;
            }
            var squared = RoundedBernstein.Product(x, x);
            var yy = RoundedBernstein.Product(y, y);
            var zz = RoundedBernstein.Product(z, z);
            for (var j = 0; j < squared.Length; j++)
                squared[j] += yy[j] + zz[j];
            if (!Inside(squared, 6))
                return false;
            seen = true;
        }
        return seen;

        // At most 127 hulls per span. Subdivision cannot improve an uncertain
        // endpoint, so stop there even if the interior still has room to refine.
        bool Inside(ReadOnlySpan<Interval> values, int depth)
        {
            token.ThrowIfCancellationRequested();
            var contained = true;
            for (var i = 0; i < values.Length; i++)
            {
                var value = values[i];
                if (!value.IsFinite)
                    return false;
                if (value.Low >= inner.High && value.High <= outer.Low)
                    continue;
                if (depth == 0 || i == 0 || i == values.Length - 1)
                    return false;
                contained = false;
            }
            if (contained)
                return true;

            Span<Interval> left = stackalloc Interval[7];
            Span<Interval> right = stackalloc Interval[7];
            values.CopyTo(left);
            right[^1] = left[^1];
            for (var level = 1; level < left.Length; level++)
            {
                for (var j = left.Length - 1; j >= level; j--)
                    left[j] = Interval.InterpolateConvex(left[j - 1], left[j], .5);
                right[^(level + 1)] = left[^1];
            }
            return Inside(left, depth - 1) && Inside(right, depth - 1);
        }
    }
}
