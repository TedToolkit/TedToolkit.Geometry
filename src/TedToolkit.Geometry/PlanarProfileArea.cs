// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the Green integral terms and conic factor in SolidCore's prism/profile.rs.

namespace TedToolkit.Geometry;

internal static class PlanarProfileArea
{
    internal static BoundedScalar Term(PlanarProfileSegment segment) => segment switch
    {
        ProfileLine line => Line(line.Start, line.End),
        ProfileArc arc => Arc(arc),
        ProfileConic conic => Conic(conic),
        ProfileBezier bezier => Bezier(bezier),
        _ => throw new ArgumentException("The profile segment form is unsupported.", nameof(segment)),
    };

    private static BoundedScalar Line(Point2d a, Point2d b)
    {
        var p = a.X * b.Y;
        var q = a.Y * b.X;
        return new((p - q) * .5, CertifiedGeometry.Gamma(3) * (Math.Abs(p) + Math.Abs(q)) * .5 + double.Epsilon);
    }

    private static BoundedScalar Arc(ProfileArc arc)
    {
        var r = arc.Radius;
        var (sin0, cos0) = Math.SinCos(arc.StartAngleRadians);
        var (sin1, cos1) = Math.SinCos(arc.StartAngleRadians + arc.SweepRadians);
        var value = (r * r * arc.SweepRadians + r * arc.Center.X * (sin1 - sin0) - r * arc.Center.Y * (cos1 - cos0)) * .5;
        var size = r * r * Math.Abs(arc.SweepRadians) + 2 * Math.Abs(r) * (Math.Abs(arc.Center.X) + Math.Abs(arc.Center.Y));
        return new(value, CertifiedGeometry.Gamma(16) * size * .5 + 8 * double.Epsilon);
    }

    private static BoundedScalar Conic(ProfileConic segment)
    {
        var (factor, factorError) = ConicFactor(segment.Weight);
        var u = segment.Apex.OffsetFrom(segment.First);
        var v = segment.Last.OffsetFrom(segment.First);
        var triangle = u.Cross(v) * .5;
        var p = segment.First.X * segment.Last.Y;
        var q = segment.First.Y * segment.Last.X;
        var size = (Math.Abs(p) + Math.Abs(q)) * .5 + Math.Abs(triangle) * factor;
        var triangleError = CertifiedGeometry.Gamma(6) * Math.Max(Math.Abs(u.X * v.Y), Math.Abs(u.Y * v.X));
        return new((p - q) * .5 + triangle * factor,
            CertifiedGeometry.Gamma(8) * size + Math.Abs(triangle) * factorError + triangleError * factor + 16 * double.Epsilon);
    }

    private static (double Value, double Error) ConicFactor(double weight)
    {
        if (!(weight > 1e-9 && weight < 1e9))
            throw new ArgumentException("A conic area requires a weight strictly between 1e-9 and 1e9.");
        var e = 1 - weight;
        if (Math.Abs(e) <= .5)
        {
            var beta = 1d / 3;
            var power = 1d;
            var sum = 0d;
            var size = 0d;
            var term = 0d;
            for (var k = 0d; k < 60; k++)
            {
                term = (k + 1) * power * beta;
                sum += term;
                size += Math.Abs(term);
                power *= 2 * e;
                beta *= (k + 3) * (k + 1) / ((2 * k + 4) * (2 * k + 5));
            }
            return (2 * weight * sum, 2 * weight * (2 * Math.Abs(term) + CertifiedGeometry.Gamma(512) * size));
        }
        var ellipse = weight < 1;
        var angle = ellipse ? Math.Acos(weight) : Math.Acosh(weight);
        var sine = ellipse ? Math.Sin(angle) : Math.Sinh(angle);
        var scale = weight / (sine * sine * sine);
        var delta = ellipse ? angle - weight * sine : weight * sine - angle;
        return (scale * delta, CertifiedGeometry.Gamma(64) * scale * (angle + weight * sine));
    }

    private static BoundedScalar Bezier(ProfileBezier segment)
    {
        var controls = segment.Controls;
        var n = controls.Length - 1;
        // Integrate the coefficients of x dy and y dx separately so cancellation
        // between nearly equal large terms is included in the error bound.
        Span<double> xy = stackalloc double[2 * n];
        Span<double> yx = stackalloc double[2 * n];
        xy.Clear();
        yx.Clear();
        var largestXY = 0d;
        var largestYX = 0d;
        for (var i = 0; i <= n; i++)
        for (var j = 0; j < n; j++)
        {
            var factor = (double)RoundedBernstein.Binomial(n, i) * RoundedBernstein.Binomial(n - 1, j) /
                RoundedBernstein.Binomial(2 * n - 1, i + j);
            var dx = (controls[j + 1].X - controls[j].X) * n;
            var dy = (controls[j + 1].Y - controls[j].Y) * n;
            var a = controls[i].X * dy * factor;
            var b = controls[i].Y * dx * factor;
            xy[i + j] += a;
            yx[i + j] += b;
            largestXY = Math.Max(Math.Abs(a), largestXY);
            largestYX = Math.Max(Math.Abs(b), largestYX);
        }
        var left = 0d;
        var right = 0d;
        var size = 0d;
        for (var k = 0; k < xy.Length; k++)
        {
            left += xy[k];
            right += yx[k];
            size += Math.Abs(xy[k]) + Math.Abs(yx[k]);
        }
        var count = 2 * n + 1;
        var productError = CertifiedGeometry.Gamma(4 * count + 8) * (largestXY + largestYX) * count;
        return new((left - right) / xy.Length * .5, (CertifiedGeometry.Gamma(4 * controls.Length + 16) * size +
            productError) / xy.Length * .5 + 64 * double.Epsilon);
    }
}
