// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the spline-to-polyline distance certificate in solidcore/src/teeth/fit.rs.

using static TedToolkit.Geometry.ToothCurveSampling;
using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public static partial class ToothOutlineFitting
{
    private const int MaximumChordSplit = 64;
    private const int CertificateWork = 2_000_000;
    private const double HullFactor = 2;

    private static double Certify(FitCurveData spline, Point2d[] points, double[] starts, double allowance, out double[] spanDistances)
    {
        spanDistances = new double[spline.Planar.ControlPoints.Length];
        var u = new double[points.Length];
        var previous = 0d;
        for (var i = 1; i < points.Length - 1; i++)
        {
            var foot = spline.Foot(points[i], i < starts.Length ? starts[i] : previous).Parameter;
            if (foot > previous)
                previous = Math.Min(foot, 1);
            u[i] = previous;
        }
        u[^1] = 1;

        // Pair the two curves with the monotone foot parameters. Subdividing only the source chords
        // improves this correspondence while leaving the source geometry unchanged to roundoff.
        var bends = new SpanBends(spline);
        var vertices = new List<Point3d>(points.Length) { new(points[0].X, points[0].Y, 0) };
        var parameters = new List<double>(points.Length) { 0 };
        var rounding = 0d;
        var work = 0;
        for (var i = 1; i < points.Length; i++)
        {
            var (a, b) = (points[i - 1], points[i]);
            var (from, to) = (u[i - 1], u[i]);
            var width = Width(from, to);
            var most = bends.GetMaximum(from, to);
            var splits = 1;
            if (HullFactor * Sag(width, most) > .25 * allowance)
            {
                var wanted = Math.Ceiling(width * Math.Sqrt(HullFactor * most / (2 * allowance)));
                if (wanted >= 1 && double.IsFinite(wanted))
                    splits = (int)Math.Min(wanted, MaximumChordSplit);
            }
            var size = Math.Max(Math.Max(Math.Abs(a.X), Math.Abs(a.Y)), Math.Max(Math.Abs(b.X), Math.Abs(b.Y)));
            var chordRounding = ((Interval)6 * CertifiedGeometry.Gamma(4) * size).High;
            var before = from;
            var earlierError = Distance(a, spline.Evaluate(from));
            var guide = 0d;
            for (var j = 1; j <= splits; j++)
            {
                Point2d vertex;
                double parameter;
                if (j == splits)
                    (vertex, parameter) = (b, to);
                else
                {
                    vertex = a.Along(b.OffsetFrom(a), j / (double)splits);
                    var guess = from + (to - from) * j / splits;
                    parameter = Math.Max(before, Math.Clamp(spline.Foot(vertex, guess).Parameter, from, to));
                    rounding = Math.Max(rounding, chordRounding);
                }
                if (++work > CertificateWork)
                    throw new ToothFitException(ToothFitRefusal.DistanceUnproved);
                var error = Distance(vertex, spline.Evaluate(parameter));
                var estimate = Math.Max(earlierError, error) + HullFactor * Sag(Width(before, parameter), bends.GetMaximum(before, parameter));
                guide = Math.Max(guide, estimate);
                vertices.Add(new(vertex.X, vertex.Y, 0));
                parameters.Add(parameter);
                (before, earlierError) = (parameter, error);
            }
            var span = SpanOf(spline.Degree, spline.Knots, .5 * (from + to));
            spanDistances[span] = Math.Max(spanDistances[span], guide);
        }

        var knots = Spread(parameters);
        double bound;
        try
        {
            var polyline = new BSplineCurve(1, vertices.ToArray(), knots);
            bound = ((Interval)spline.Spatial.GetCertifiedDeviationBound(polyline) + rounding).High;
        }
        catch (ArithmeticException error)
        {
            throw new ToothFitException(ToothFitRefusal.DistanceUnproved, inner: error);
        }
        var worst = 0;
        for (var i = 1; i < spanDistances.Length; i++)
            if (spanDistances[i] >= spanDistances[worst])
                worst = i;
        spanDistances[worst] = Math.Max(spanDistances[worst], bound);
        return bound;
    }

    private static double[] Spread(IReadOnlyList<double> parameters)
    {
        var expanded = new double[parameters.Count + 2];
        expanded[^1] = 1;
        for (var i = 0; i < parameters.Count;)
        {
            var value = parameters[i];
            var j = i;
            while (j + 1 < parameters.Count && parameters[j + 1] == value)
                j++;
            if (j == i)
                expanded[i + 1] = value;
            else
            {
                var divisor = 2d * (j - i + 1);
                if (j + 1 < parameters.Count)
                {
                    var next = parameters[j + 1];
                    for (var k = i; k <= j; k++)
                        expanded[k + 1] = value + (next - value) * (k - i) / divisor;
                }
                else if (i > 0)
                {
                    var before = parameters[i - 1];
                    for (var k = i; k <= j; k++)
                        expanded[k + 1] = value - (value - before) * (j - k) / divisor;
                }
            }
            i = j + 1;
        }
        for (var i = 2; i + 1 < expanded.Length; i++)
            if (!(expanded[i] > expanded[i - 1]))
                throw new ToothFitException(ToothFitRefusal.DistanceUnproved);
        return expanded;
    }

    private sealed class SpanBends
    {
        private readonly List<(double From, double To, double Bend)> _spans = [];
        private int _next;

        public SpanBends(FitCurveData spline)
        {
            for (var i = spline.Degree; i < spline.Planar.ControlPoints.Length; i++)
                if (spline.Knots[i] < spline.Knots[i + 1])
                    _spans.Add((spline.Knots[i], spline.Knots[i + 1], spline.Planar.GetSpanDerivativeBounds(i).MaximumAcceleration));
        }

        public double GetMaximum(double first, double last)
        {
            while (_next + 1 < _spans.Count && _spans[_next].To < first)
                _next++;
            var found = false;
            var maximum = 0d;
            for (var i = _next; i < _spans.Count && _spans[i].From <= last; i++)
            {
                var span = _spans[i];
                if (span.To < first)
                    continue;
                found = true;
                maximum = Math.Max(maximum, span.Bend);
            }
            return found && !double.IsNaN(maximum) ? maximum : double.PositiveInfinity;
        }
    }

    private static double Width(double from, double to) => to > from ? Math.BitIncrement(to - from) : 0;

    private static double Sag(double width, double bend) => width > 0 ? ((Interval)width * width * .125 * bend).High : 0;
}
