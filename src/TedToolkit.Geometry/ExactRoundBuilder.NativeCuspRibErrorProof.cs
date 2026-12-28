// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts blend/fillet_geom/tangent_end_rib/certificate.rs::{piece,first_over,
// second_over,distance,span_bound} for an even contact order with no standoff.

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private enum NativeCuspRibBoundKind { Within, Over, Unenclosed, Open }

    private readonly record struct NativeCuspRibBound(NativeCuspRibBoundKind Kind, double Distance = 0);

    private sealed partial class NativeCuspRibSystem
    {
        private const int ErrorCount = 7;
        private const int SpanLevels = 6;
        private const NativeCuspRibBoundKind Over = NativeCuspRibBoundKind.Over;
        private const NativeCuspRibBoundKind Unenclosed = NativeCuspRibBoundKind.Unenclosed;
        private const NativeCuspRibBoundKind Within = NativeCuspRibBoundKind.Within;

        internal NativeCuspRibBound ReadSpanBound(NativeTangentRibCurves curves, double t0, double[] y0,
            double t1, double[] y1, double tolerance, Func<double, double[], double[]?> solve,
            Bounds2d endDomain, CancellationToken cancellationToken)
        {
            if (!TryRoot(t0, y0, out var a) || !TryRoot(t1, y1, out var b))
                return new(Unenclosed);
            var maximum = 0.0;
            var pending = new Stack<(NativeCuspRibProofPoint Start, NativeCuspRibProofPoint End, int Depth)>();
            pending.Push((a, b, 0));
            while (pending.TryPop(out var current))
            {
                cancellationToken.ThrowIfCancellationRequested();
                (a, b, var depth) = current;
                var first = ReadErrors(curves, a, 0, new(a.T, a.T));
                var last = ReadErrors(curves, b, 0, new(b.T, b.T));
                if (first is null || last is null)
                    return new(Unenclosed);
                if (Magnitude(first[0], first[1], first[2]) > tolerance || Magnitude(last[0], last[1], last[2]) > tolerance)
                    return new(Over);
                var t = .5 * (a.T + b.T);
                var guess = new double[3];
                for (var i = 0; i < guess.Length; i++)
                    guess[i] = .5 * (a.Guess[i] + b.Guess[i]);
                var mid = solve(t, guess) ?? guess;
                var bound = ReadPiece(curves, a, b, first, last, mid, tolerance, endDomain);
                if (bound is { } accepted && accepted <= tolerance)
                {
                    maximum = Math.Max(maximum, accepted);
                    continue;
                }
                if (depth >= SpanLevels)
                    return new(bound.HasValue ? Over : Unenclosed);
                if (!TryRoot(t, mid, out var m))
                    return new(Unenclosed);
                pending.Push((m, b, depth + 1));
                pending.Push((a, m, depth + 1));
            }
            return new(Within, maximum);
        }

        private double? ReadPiece(NativeTangentRibCurves curves, NativeCuspRibProofPoint a, NativeCuspRibProofPoint b,
            double[] first, double[] last, double[] mid, double tolerance, Bounds2d endDomain)
        {
            if (ReadPath(a, b, mid) is not { } path)
                return null;
            var t = new RoundedInterval(a.T, b.T);
            var width = (RoundedInterval)b.T - a.T;
            var bounds = new double[ErrorCount];
            Array.Fill(bounds, double.PositiveInfinity);
            var d2 = ReadErrors(curves, new(.5 * (a.T + b.T), mid, path.Hull), 2, t);
            if (d2 is not null)
            {
                var factor = width * width / 8;
                for (var i = 0; i < bounds.Length; i++)
                    bounds[i] = ((RoundedInterval)Math.Max(first[i], last[i]) + factor * d2[i]).High;
            }
            var primary = ReadDistance(t, path.Hull, bounds, endDomain);
            if (primary is { } accepted && accepted <= tolerance)
                return accepted;
            var tm = .5 * (a.T + b.T);
            if (!TryRoot(tm, mid, out var m) || !path.Holds(m) ||
                ReadErrors(curves, m, 0, tm) is not { } em ||
                ReadErrors(curves, new(tm, mid, path.Hull), 1, t) is not { } d1)
                return primary;
            var half = width / 2;
            for (var i = 0; i < bounds.Length; i++)
                bounds[i] = Math.Min(bounds[i], ((RoundedInterval)em[i] + half * d1[i]).High);
            return ReadDistance(t, path.Hull, bounds, endDomain);
        }

        private double[]? ReadErrors(NativeTangentRibCurves curves, NativeCuspRibProofPoint point,
            int order, RoundedInterval t)
        {
            var y = point.Root;
            var sigma = Sigma(t);
            if (!_end(y[1], y[2], order, out var e) ||
                !ReadCurve(curves.Spatial, t, order, out var c3) ||
                !ReadCurve(curves.FilletUv, t, order, out var cf) ||
                !ReadCurve(curves.EndUv, t, order, out var ce))
                return null;
            if (order == 0)
                return Errors(c3, cf, ce, e.Position, sigma, y);
            if (!_fillet(y[0], sigma, order, out var s))
                return null;
            var first = s.U;
            var second = e.U * -1;
            var third = e.V * -1;
            if (!TrySolveOver(first, second, third, s.V * -_sigmaRate, out var d1))
                return null;
            if (order == 1)
                return Errors(c3, cf, ce, e.U * d1[1] + e.V * d1[2], _sigmaRate, d1);

            var ds = (RoundedInterval)_sigmaRate;
            var two = (RoundedInterval)2;
            var s2 = s.VV * (ds * ds) + s.UV * (two * ds * d1[0]) + s.UU * (d1[0] * d1[0]);
            var e2 = e.UU * (d1[1] * d1[1]) + e.UV * (two * d1[1] * d1[2]) + e.VV * (d1[2] * d1[2]);
            if (!TrySolveOver(first, second, third, (s2 - e2) * -1, out var d2))
                return null;
            return Errors(c3, cf, ce, e2 + (e.U * d2[1] + e.V * d2[2]), default, d2);

            static double[] Errors(RoundedVector3d c3, RoundedVector3d cf, RoundedVector3d ce, RoundedVector3d x,
                RoundedInterval sigma, RoundedInterval[] y) =>
                [(c3.X - x.X).Magnitude, (c3.Y - x.Y).Magnitude, (c3.Z - x.Z).Magnitude,
                    (cf.Y - sigma).Magnitude, (cf.X - y[0]).Magnitude, (ce.X - y[1]).Magnitude, (ce.Y - y[2]).Magnitude];
        }

        private double? ReadDistance(RoundedInterval t, RoundedInterval[] y, double[] c, Bounds2d endDomain)
        {
            if (Array.Exists(c, static x => !double.IsFinite(x)) ||
                !_fillet(Wide(y[0], c[4]), Wide(Sigma(t), c[3]), 1, out var s) ||
                !_end(Clip(Wide(y[1], c[5]), endDomain.U), Clip(Wide(y[2], c[6]), endDomain.V), 1, out var e))
                return null;
            var spatial = Magnitude(c[0], c[1], c[2]);
            var first = ((RoundedInterval)Magnitude(s.V) * c[3] + (RoundedInterval)Magnitude(s.U) * c[4]).High;
            var second = ((RoundedInterval)Magnitude(e.U) * c[5] + (RoundedInterval)Magnitude(e.V) * c[6]).High;
            return double.IsFinite(spatial) && double.IsFinite(first) && double.IsFinite(second)
                ? Math.Max(spatial, Math.Max(first, second)) : null;

            static RoundedInterval Wide(RoundedInterval x, double r) => x + new RoundedInterval(-r, r);
            static RoundedInterval Clip(RoundedInterval x, ParameterInterval t)
            {
                var a = Math.Max(x.Low, t.Min);
                var b = Math.Min(x.High, t.Max);
                return a <= b ? new(a, b) : x;
            }
        }

        private static bool TrySolveOver(RoundedVector3d a, RoundedVector3d b, RoundedVector3d c, RoundedVector3d goal,
            out RoundedInterval[] answer)
        {
            answer = [];
            ReadOnlySpan<RoundedInterval> jacobian = [a.X, b.X, c.X, a.Y, b.Y, c.Y, a.Z, b.Z, c.Z];
            if (!TryInverseOfRows(jacobian, out var inverse))
                return false;
            Span<RoundedInterval> contraction = stackalloc RoundedInterval[9];
            var q = KrawczykRootSolver.GetContraction(inverse, jacobian, 3, contraction);
            if (!(q < 1))
                return false;
            ReadOnlySpan<RoundedInterval> g = [goal.X, goal.Y, goal.Z];
            Span<RoundedInterval> product = stackalloc RoundedInterval[3];
            var size = 0.0;
            for (var i = 0; i < 3; i++)
            {
                RoundedInterval sum = 0;
                for (var j = 0; j < 3; j++)
                    sum += inverse[3 * i + j] * g[j];
                product[i] = sum;
                size = Math.Max(size, sum.Magnitude);
            }
            var radius = ((RoundedInterval)size / ((RoundedInterval)1 - q)).High;
            if (!double.IsFinite(radius))
                return false;
            var box = new RoundedInterval(-radius, radius);
            answer = new RoundedInterval[3];
            for (var i = 0; i < answer.Length; i++)
            {
                var x = product[i];
                for (var j = 0; j < answer.Length; j++)
                    x += contraction[3 * i + j] * box;
                answer[i] = x;
            }
            return true;
        }

        private static bool ReadCurve(BSplineCurve curve, RoundedInterval t, int order, out RoundedVector3d value)
        {
            value = default;
            if (!ReadNativeCuspRibCurveJet(curve, t, order, out var jet))
                return false;
            value = order == 0 ? jet.Position : order == 1 ? jet.First : jet.Second;
            return true;
        }

        private static double Magnitude(RoundedVector3d x) => Magnitude(x.X.Magnitude, x.Y.Magnitude, x.Z.Magnitude);

        private static double Magnitude(double x, double y, double z) =>
            new RoundedVector3d(x, y, z).Length().High;
    }

    // fillet_section/certificate.rs::curve_derivs_over. The fitted polynomials'
    // derivatives are enclosed by a Taylor expansion on their intersecting spans.
    private static bool ReadNativeCuspRibCurveJet(BSplineCurve curve, RoundedInterval t, int order,
        out SurfaceCertification.GapCurveJet jet)
    {
        jet = default;
        var knots = curve.Knots;
        var degree = curve.Degree;
        var positions = curve.ControlPoints;
        var weights = curve.Weights;
        var from = SplineBasis.FindSpan(knots, degree, t.Low, SplineKnotSide.Right);
        var to = SplineBasis.FindSpan(knots, degree, t.High, SplineKnotSide.Right);
        var found = false;
        var derivatives = new RoundedVector3d[3];
        var denominator = new RoundedInterval[3];
        for (var k = from; k <= to; k++)
        {
            if (knots[k] >= knots[k + 1])
                continue;
            var a = k == degree ? t.Low : Math.Max(t.Low, knots[k]);
            var b = k + 1 == positions.Length ? t.High : Math.Min(t.High, knots[k + 1]);
            if (a > b || a == b && t.Low < t.High)
                continue;
            var middle = .5 * (a + b);
            var dt = new RoundedInterval(a, b) - middle;
            var basis = SplineBasis.ReadRoundedDerivatives(knots, degree, k, middle);
            var am = new RoundedVector3d[degree + 1];
            var wm = new RoundedInterval[degree + 1];
            for (var d = 0; d <= degree; d++)
            for (var j = 0; j <= degree; j++)
            {
                var index = k + j - degree;
                var p = positions[index];
                var w = weights.IsEmpty ? 1 : weights[index];
                am[d] += new RoundedVector3d(p.X * w, p.Y * w, p.Z * w) * basis[d, j];
                wm[d] += w * basis[d, j];
            }
            for (var d = 0; d <= order; d++)
            {
                RoundedVector3d sum = default;
                RoundedInterval weight = 0;
                RoundedInterval power = 1;
                var factorial = 1.0;
                for (var j = d; j <= degree; j++)
                {
                    if (j > d)
                    {
                        power *= dt;
                        factorial *= j - d;
                    }
                    var factor = power * ((RoundedInterval)1 / factorial);
                    sum += am[j] * factor;
                    weight += wm[j] * factor;
                }
                denominator[d] = weight;
                if (d > 0)
                    sum -= derivatives[d - 1] * ((RoundedInterval)d * denominator[1]);
                if (d > 1)
                    sum -= derivatives[0] * denominator[2];
                derivatives[d] = sum / denominator[0];
            }
            var p0 = derivatives[0];
            var p1 = derivatives[1];
            var p2 = derivatives[2];
            if (!p0.IsFinite || !p1.IsFinite || !p2.IsFinite)
                return false;
            jet = found ? new(Hull(jet.Position, p0), Hull(jet.First, p1), Hull(jet.Second, p2)) : new(p0, p1, p2);
            found = true;
        }
        return found;

        static RoundedVector3d Hull(RoundedVector3d a, RoundedVector3d b) =>
            new(a.X.Hull(b.X), a.Y.Hull(b.Y), a.Z.Hull(b.Z));
    }
}
