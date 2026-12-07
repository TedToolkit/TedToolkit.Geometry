// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts valley classification and bracketing in ssi/src/trace2d.rs::{valley,sweep_sides,sweep_lines}.

namespace TedToolkit.Geometry;

public sealed partial class SplineImplicitField
{
    private sealed partial class FieldTrace
    {
        private bool TryTraceQuadraticValleys(SplineImplicitField field)
        {
            var uv = field.Domain.Midpoint;
            var jet = surface.EvaluateWithDerivatives(uv.X, uv.Y);
            return TryAxis(SurfaceParameterAxis.U, jet.DerivativeU.Length * field.Domain.Width, field._continuesAfterU)
                || TryAxis(SurfaceParameterAxis.V, jet.DerivativeV.Length * field.Domain.Height, field._continuesAfterV);

            bool TryAxis(SurfaceParameterAxis axis, double span, bool continuesAfter)
            {
                var degree = axis == SurfaceParameterAxis.U ? field.Polynomial.DegreeU : field.Polynomial.DegreeV;
                if (degree < 2 || !(span > 0 && double.IsFinite(span)))
                    return false;
                var slope = field.Polynomial.Differentiate(axis);
                var curvature = slope.Differentiate(axis);
                var clear = RoundingThreshold * field._coefficientScale;
                if (!StrictDerivativeBounds(curvature, clear, out var minimum, out _))
                    return false;
                var sign = Math.Sign(curvature.Coefficients[0]);
                var reach = resolution / span;
                var limit = .5 * minimum * reach * reach;
                if (continuesAfter && MaximumAbsolute(slope.GetIsoparametricCoefficients(axis, 1)) <= clear)
                    return MaximumAbsolute(field.Polynomial.GetIsoparametricCoefficients(axis, 1)) <= limit;

                var derivativeField = new SplineImplicitField(slope, field.Domain, true,
                    field._continuesAfterU, field._continuesAfterV, field._coefficientScale);
                if (!derivativeField.TryGetMonotoneSections(axis, out var valleys) || valleys.Length == 0)
                    return false;
                var search = new QuadraticValley(field, axis, slope, curvature, sign, minimum, limit, clear, cancellationToken);
                if (!search.TryCollect(valleys, out var sections, out var meetings))
                    return false;
                _sections.AddRange(sections);
                foreach (var meeting in meetings)
                    AddJunction(meeting, []);
                return true;
            }
        }
    }

    private sealed class QuadraticValley(SplineImplicitField field, SurfaceParameterAxis across,
        BernsteinSurfacePolynomial slope, BernsteinSurfacePolynomial curvature, int sign, double minimum,
        double limit, double clear, CancellationToken cancellationToken)
    {
        private readonly SurfaceParameterAxis _sweep = across == SurfaceParameterAxis.U ? SurfaceParameterAxis.V : SurfaceParameterAxis.U;

        internal bool TryCollect(SplineImplicitSection[] valleys, out List<SplineImplicitSection> sections,
            out List<Point2d> meetings)
        {
            sections = [];
            meetings = [];
            var from = 0d;
            double[]? lowRoots = null;
            double[]? highRoots = null;
            foreach (var valley in valleys)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var range = valley.UnitSweep;
                var kind = Classify(valley);
                if (kind == ValleyKind.Unresolved)
                    return false;
                if (range.Min > from && !ReadGap(new(from, range.Min), sections))
                    return false;
                if (kind == ValleyKind.Tangent)
                    sections.Add(valley.AsTangent());
                if (kind == ValleyKind.Split)
                {
                    if (!ReadEdges())
                        return false;
                    var contacts = FindMeetings(valley);
                    AddSide(valley, contacts, lowRoots!, true, sections);
                    AddSide(valley, contacts, highRoots!, false, sections);
                    foreach (var station in contacts)
                    {
                        var q = valley.EvaluateUnit(station);
                        meetings.Add(new(field.Domain.U.Evaluate(q.X), field.Domain.V.Evaluate(q.Y)));
                    }
                }
                from = Math.Max(from, range.Max);
            }
            return from >= 1 || ReadGap(new(from, 1), sections);

            bool ReadEdges()
            {
                if (lowRoots is not null && highRoots is not null)
                    return true;
                var low = field.Polynomial.GetIsoparametricCoefficients(across, 0);
                var high = field.Polynomial.GetIsoparametricCoefficients(across, 1);
                return Bezier.TryFindBernsteinRoots(low, clear, out lowRoots) && Bezier.TryFindBernsteinRoots(high, clear, out highRoots);
            }

            bool ReadGap(ParameterInterval range, List<SplineImplicitSection> output)
            {
                if (!ReadEdges())
                    return false;
                var cuts = InteriorCuts(range, lowRoots!, highRoots!);
                foreach (var interval in Intervals(cuts, range))
                    if ((At(interval.Midpoint, 0) > 0) != (At(interval.Midpoint, 1) > 0))
                        output.Add(new(field.Polynomial, slope, field.Domain, _sweep, interval, null));
                return true;
            }
        }

        private void AddSide(SplineImplicitSection valley, double[] contacts, double[] edgeRoots, bool below,
            List<SplineImplicitSection> sections)
        {
            var range = valley.UnitSweep;
            var cuts = InteriorCuts(range, edgeRoots, contacts);
            foreach (var interval in Intervals(cuts, range))
                if (sign * At(interval.Midpoint, below ? 0 : 1) > 0)
                    sections.Add(SplineImplicitSection.BesideValley(field.Polynomial, slope, valley, interval, below,
                        Array.IndexOf(contacts, interval.Min) >= 0, Array.IndexOf(contacts, interval.Max) >= 0));
        }

        private double[] FindMeetings(SplineImplicitSection valley)
        {
            var range = valley.UnitSweep;
            var derivative = field.Polynomial.Differentiate(_sweep);
            var output = new List<double>();
            const int partitions = 32;
            var from = range.Min;
            var fromSlope = Slope(from);
            if (fromSlope <= 0)
                Add(from);
            for (var i = 1; i <= partitions; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var to = range.Evaluate((double)i / partitions);
                var toSlope = Slope(to);
                if (fromSlope > 0 && toSlope <= 0)
                {
                    var lo = from;
                    var hi = to;
                    for (var step = 0; step < 60; step++)
                    {
                        var mid = double.Lerp(lo, hi, .5);
                        if (mid <= lo || mid >= hi)
                            break;
                        if (Slope(mid) > 0)
                            lo = mid;
                        else
                            hi = mid;
                    }
                    Add(double.Lerp(lo, hi, .5));
                }
                (from, fromSlope) = (to, toSlope);
            }
            if (fromSlope >= 0)
                Add(range.Max);
            return output.ToArray();

            double Slope(double station)
            {
                var uv = valley.EvaluateUnit(station);
                return sign * derivative.Evaluate(uv.X, uv.Y);
            }

            void Add(double station)
            {
                var uv = valley.EvaluateUnit(station);
                if (sign * field.Polynomial.Evaluate(uv.X, uv.Y) >= -clear &&
                    (output.Count == 0 || station - output[^1] > 1e-15))
                    output.Add(station);
            }
        }

        private double At(double swept, double solved) =>
            _sweep == SurfaceParameterAxis.U ? field.Polynomial.Evaluate(swept, solved) : field.Polynomial.Evaluate(solved, swept);

        private static double[] InteriorCuts(ParameterInterval range, double[] first, double[] second)
        {
            var cuts = first.Concat(second).Where(x => x > range.Min && x < range.Max).ToArray();
            Array.Sort(cuts);
            return cuts;
        }

        private static IEnumerable<ParameterInterval> Intervals(double[] cuts, ParameterInterval range)
        {
            var from = range.Min;
            foreach (var to in cuts)
            {
                if (to <= from + 1e-15 || to >= range.Max - 1e-15)
                    continue;
                yield return new(from, to);
                from = to;
            }
            if (range.Max > from + 1e-15)
                yield return new(from, range.Max);
        }

        private ValleyKind Classify(SplineImplicitSection valley)
        {
            var range = valley.UnitSweep;
            var a = valley.EvaluateUnit(range.Min);
            var b = valley.EvaluateUnit(range.Max);
            var m = valley.EvaluateUnit(range.Midpoint);
            var first = sign * field.Polynomial.Evaluate(a.X, a.Y);
            var last = sign * field.Polynomial.Evaluate(b.X, b.Y);
            var middle = sign * field.Polynomial.Evaluate(m.X, m.Y);
            var low = Math.Min(first, Math.Min(last, middle));
            var high = Math.Max(first, Math.Max(last, middle));
            if (high <= clear && low < -limit && Prove(ValleyKind.Split))
                return ValleyKind.Split;
            if (low >= -limit && high <= limit && Prove(ValleyKind.Tangent))
                return ValleyKind.Tangent;
            if (low > limit && Prove(ValleyKind.Clear))
                return ValleyKind.Clear;
            return ValleyKind.Unresolved;

            bool Prove(ValleyKind kind)
            {
                var chords = new Stack<(double From, Point2d A, double To, Point2d B)>();
                chords.Push((range.Min, a, range.Max, b));
                var budget = 64;
                while (chords.TryPop(out var chord))
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    var (lo, hi) = Bound(chord.A, chord.B);
                    var proved = kind switch
                    {
                        ValleyKind.Split => hi <= clear,
                        ValleyKind.Tangent => lo >= -limit && hi <= limit,
                        _ => lo > limit,
                    };
                    if (proved)
                        continue;
                    if (--budget == 0)
                        return false;
                    var station = double.Lerp(chord.From, chord.To, .5);
                    if (station <= chord.From || station >= chord.To)
                        return false;
                    var uv = valley.EvaluateUnit(station);
                    chords.Push((station, uv, chord.To, chord.B));
                    chords.Push((chord.From, chord.A, station, uv));
                }
                return true;
            }
        }

        private (double Low, double High) Bound(Point2d a, Point2d b)
        {
            var g = field.Polynomial.GetSegmentCoefficients(a, b);
            var d = slope.GetSegmentCoefficients(a, b);
            var reach = d.Max(static x => Math.Abs(x)) / minimum;
            var padU = across == SurfaceParameterAxis.U ? reach : 0;
            var padV = across == SurfaceParameterAxis.V ? reach : 0;
            var u = Enclose(a.X, b.X, padU);
            var v = Enclose(a.Y, b.Y, padV);
            var (low, high) = curvature.Restrict(u, v).CoefficientBounds;
            var kMin = Math.Min(Math.Abs(low), Math.Abs(high));
            var kMax = Math.Max(Math.Abs(low), Math.Abs(high));
            var squared = BernsteinPolynomial.Multiply(d, d);
            var degree = Math.Max(g.Length, squared.Length) - 1;
            if (g.Length <= degree)
                g = BernsteinPolynomial.Elevate(g, degree);
            if (squared.Length <= degree)
                squared = BernsteinPolynomial.Elevate(squared, degree);
            var lower = double.PositiveInfinity;
            var upper = double.NegativeInfinity;
            // Each line's signed minimum is bounded by subtracting the squared slope with the extreme curvatures.
            for (var i = 0; i <= degree; i++)
            {
                lower = Math.Min(lower, sign * g[i] - squared[i] / (2 * kMin));
                upper = Math.Max(upper, sign * g[i] - squared[i] / (2 * kMax));
            }
            return (lower, upper);

            static ParameterInterval Enclose(double a, double b, double padding) =>
                new(Math.Max(0, Math.Min(a, b) - padding), Math.Min(1, Math.Max(a, b) + padding));
        }

        private enum ValleyKind { Unresolved, Split, Tangent, Clear }
    }
}
