// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-kernel/src/curve/curve/turning.rs (projected, bezier_points, bspline_pieces, hermite_pieces, isolate).

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

internal static partial class CurveDirectionalEnds
{
    private const double Epsilon = 2.2204460492503131e-16;
    private const int MaximumDepth = 200;
    private const int MaximumNodes = 1 << 20;
    private const int CancellationPoll = 1024;

    private static void AddSplineEnds(BSplineCurve curve, ParameterInterval range, Point3d origin, Vector3d axis,
        Action<Point3d> include, CancellationToken token)
    {
        var projected = new Coefficient[curve.ControlPoints.Length];
        var weights = new Coefficient[projected.Length];
        var rational = !curve.Weights.IsEmpty;
        for (var i = 0; i < projected.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            var point = curve.ControlPoints[i];
            var weight = rational ? curve.Weights[i] : 1;
            weights[i] = new(weight, 0);
            // The managed spline stores Cartesian controls. Enclose the multiplication that supplies its homogeneous ones.
            projected[i] = Project(((Interval)point.X).TightMultiply(weight), ((Interval)point.Y).TightMultiply(weight),
                ((Interval)point.Z).TightMultiply(weight), weight, origin, axis);
        }
        AddSplineStations(curve.Degree, curve.Knots, projected, weights, rational, range,
            parameter => include(Evaluate(curve, parameter)), token);
    }

    private static void AddSplineEnds(HomogeneousBSplineCurve curve, ParameterInterval range, Point3d origin, Vector3d axis,
        Action<Point3d> include, CancellationToken token)
    {
        var projected = new Coefficient[curve.ControlPoints.Length];
        var weights = new Coefficient[projected.Length];
        for (var i = 0; i < projected.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            var point = curve.ControlPoints[i];
            weights[i] = new(point.Weight, 0);
            projected[i] = Project(point.Numerator.X, point.Numerator.Y, point.Numerator.Z, point.Weight, origin, axis);
        }
        AddSplineStations(curve.Degree, curve.Knots, projected, weights, rational: true, range,
            parameter => include(Evaluate(curve, parameter)), token);
    }

    // Native pcurve monotone_breaks uses the same isolator on each stored coordinate, without the directional projection.
    internal static double[] ReadMonotoneBreaks(BSplineCurve curve, CancellationToken token)
    {
        var range = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
        var stations = new SortedSet<double>();
        foreach (var knot in curve.Knots)
        {
            token.ThrowIfCancellationRequested();
            if (range.Contains(knot))
                stations.Add(knot);
        }
        if (curve.Degree <= 1)
            return stations.ToArray();

        var rational = !curve.Weights.IsEmpty;
        var x = new Coefficient[curve.ControlPoints.Length];
        var y = new Coefficient[x.Length];
        var weights = new Coefficient[x.Length];
        for (var i = 0; i < x.Length; i++)
        {
            token.ThrowIfCancellationRequested();
            var point = curve.ControlPoints[i];
            var weight = rational ? curve.Weights[i] : 1;
            x[i] = WeightedCoordinate(point.X, weight);
            y[i] = WeightedCoordinate(point.Y, weight);
            weights[i] = new(weight, 0);
        }
        AddSplineStations(curve.Degree, curve.Knots, x, weights, rational, range, Add, token);
        AddSplineStations(curve.Degree, curve.Knots, y, weights, rational, range, Add, token);
        return stations.ToArray();

        void Add(double parameter) => stations.Add(parameter);

        // A managed rational spline stores Cartesian controls; bound the conversion to its weighted coordinates.
        static Coefficient WeightedCoordinate(double coordinate, double weight)
        {
            var value = coordinate * weight;
            return new(value, weight == 1 ? 0 : Gamma(1) * Math.Abs(value));
        }
    }

    private static void AddSplineStations(int degree, ReadOnlySpan<double> knots,
        Coefficient[] projected, Coefficient[] weights, bool rational, ParameterInterval range,
        Action<double> include, CancellationToken token)
    {
        var varies = false;
        var first = projected[0].Value / weights[0].Value;
        for (var i = 0; i < projected.Length; i++)
        {
            if (!projected[i].IsFinite || !weights[i].IsFinite || !(weights[i].Value > 0))
                throw new ArithmeticException("A directional curve control or weight is invalid.");
            varies |= projected[i].Error > 0 || projected[i].Value / weights[i].Value != first;
        }
        foreach (var knot in knots)
        {
            token.ThrowIfCancellationRequested();
            if (knot > range.Min && knot < range.Max)
                include(knot);
        }
        if (degree == 0 || !varies && (!rational || range.Min >= knots[degree] && range.Max <= knots[projected.Length]))
            return;
        if (degree >= 32)
            throw new ArithmeticException("The spline degree exceeds the directional-extrema evaluator's range.");

        var subdivisions = 0;
        for (var span = degree; span < projected.Length; span++)
        {
            token.ThrowIfCancellationRequested();
            var lo = knots[span];
            var hi = knots[span + 1];
            if (lo == hi)
                continue;
            if (!(lo < hi && double.IsFinite(lo) && double.IsFinite(hi)))
                throw new ArithmeticException("A directional curve span is invalid.");
            AddSpan(knots, span, lo, hi, 0);
        }

        // The continued polynomial is the blossom of the original end span, evaluated at the new limits.
        if (range.Min < knots[degree])
            AddSpan(knots, SplineBasis.FindSpan(knots, degree, knots[degree]), range.Min, knots[degree], MaximumDepth);
        if (range.Max > knots[projected.Length])
            AddSpan(knots, SplineBasis.FindSpan(knots, degree, knots[projected.Length], SplineKnotSide.Left),
                knots[projected.Length], range.Max, MaximumDepth);

        void AddSpan(ReadOnlySpan<double> localKnots, int span, double lo, double hi, int remaining)
        {
            token.ThrowIfCancellationRequested();
            var support = span - degree;
            var spanKnots = localKnots.Slice(support + 1, 2 * degree);
            var values = ExtractBezier(projected.AsSpan(support, degree + 1), spanKnots, lo, hi);
            var weight = rational ? ExtractBezier(weights.AsSpan(support, degree + 1), spanKnots, lo, hi) :
                Enumerable.Repeat(new Coefficient(1, 0), degree + 1).ToArray();
            // A negative interior Bezier weight need not imply a pole. Re-extract both halves until
            // every weight enclosure is positive. A nonpositive endpoint cannot be repaired by subdivision.
            if (rational && weight.Any(w => !(w.Value > w.Error)))
            {
                var mid = .5 * lo + .5 * hi;
                if (remaining == 0 || !(lo < mid && mid < hi) || !(weight[0].Value > weight[0].Error) ||
                    !(weight[^1].Value > weight[^1].Error) || ++subdivisions > MaximumNodes)
                    throw new ArithmeticException("A continued spline weight cannot be certified positive.");
                AddSpan(localKnots, span, lo, mid, remaining - 1);
                AddSpan(localKnots, span, mid, hi, remaining - 1);
                return;
            }
            var piece = MakePiece(lo, hi, values, weight, rational);
            AddIsolatedStations(piece, range, include, ref subdivisions, token);
        }
    }

    // Extract scalar Bezier points by the de Boor blossom on the original knot span, carrying the native error bound.
    private static Coefficient[] ExtractBezier(ReadOnlySpan<Coefficient> values, ReadOnlySpan<double> knots,
        double a, double b)
    {
        var degree = values.Length - 1;
        var result = new Coefficient[values.Length];
        for (var i = 0; i <= degree; i++)
        {
            var work = values.ToArray();
            for (var r = 1; r <= degree; r++)
            {
                var t = r <= degree - i ? a : b;
                for (var l = degree; l >= r; l--)
                {
                    var p = work[l - 1];
                    var q = work[l];
                    var lo = knots[l - 1];
                    var hi = knots[l + degree - r];
                    if (t == lo)
                        work[l] = p;
                    else if (t == hi)
                        work[l] = q;
                    else
                    {
                        var fraction = (t - lo) / (hi - lo);
                        var value = (1 - fraction) * p.Value + fraction * q.Value;
                        var error = (Math.Max(p.Error, q.Error) + Gamma(7) * (Math.Abs(p.Value) + Math.Abs(q.Value))) * (1 + Gamma(5));
                        if (fraction is < 0 or > 1)
                        {
                            var growth = Math.Abs(1 - fraction) + Math.Abs(fraction);
                            error = growth * (Math.Max(p.Error, q.Error) + Gamma(7) * (Math.Abs(p.Value) + Math.Abs(q.Value))) *
                                (1 + Gamma(16));
                        }
                        work[l] = new(value, error);
                    }
                }
            }
            result[i] = work[degree];
        }
        return result;
    }

    private static Piece MakePiece(double lo, double hi, Coefficient[] x, Coefficient[] w, bool rational)
    {
        var degree = x.Length - 1;
        var scale = 0d;
        var minimumWeight = double.PositiveInfinity;
        for (var i = 0; i < x.Length; i++)
        {
            scale = Math.Max(scale, Math.Abs(x[i].Value / w[i].Value));
            minimumWeight = Math.Min(minimumWeight, (w[i].Value - w[i].Error) * (1 - Gamma(3)));
        }
        if (!rational)
        {
            var numerator = new Coefficient[degree];
            for (var i = 0; i < degree; i++)
            {
                var value = degree * (x[i + 1].Value - x[i].Value);
                var error = Gamma(2) * Math.Abs(value) + (1 + Gamma(2)) * degree * (x[i + 1].Error + x[i].Error);
                numerator[i] = new(value, error);
            }
            return new(lo, hi, numerator, 1, scale, x, w);
        }

        // N = X'W - XW' in Bernstein form, keeping the native difference-of-products and error accumulation.
        var q = 2 * degree - 1;
        var g = Gamma(degree + 11);
        var rationalNumerator = new Coefficient[q + 1];
        for (var m = 0; m <= q; m++)
        {
            var sum = 0d;
            var magnitude = 0d;
            var extraction = 0d;
            for (var k = 0; k < degree && k <= m; k++)
            {
                var j = m - k;
                if (j > degree)
                    continue;
                var factor = Binomial(degree - 1, k) * Binomial(degree, j) / Binomial(q, m);
                var (a, ma, ea) = Difference(k + 1, j);
                var (b, mb, eb) = Difference(k, j);
                sum += factor * (a - b);
                magnitude += factor * (ma + mb);
                extraction += factor * (ea + eb);
            }
            rationalNumerator[m] = new(degree * sum, g * degree * magnitude + (1 + g) * degree * extraction);
        }
        return new(lo, hi, rationalNumerator, minimumWeight, scale, x, w);

        (double Value, double Magnitude, double Error) Difference(int i, int j)
        {
            var a = x[i];
            var b = x[j];
            var wa = w[i];
            var wb = w[j];
            var left = a.Value * wb.Value;
            var right = b.Value * wa.Value;
            return (left - right, Math.Abs(left) + Math.Abs(right),
                a.Error * (wb.Value + wb.Error) + wb.Error * Math.Abs(a.Value) +
                b.Error * (wa.Value + wa.Error) + wa.Error * Math.Abs(b.Value));
        }
    }

    private static void AddHermiteEnds(HermiteCurve3d curve, ParameterInterval range, Vector3d axis,
        Action<Point3d> include, CancellationToken token)
    {
        // Match the managed Hermite evaluation using the endpoint chord; a common translation cancels before forming the power coefficients.
        var chord = curve.End.OffsetFrom(curve.Start);
        var b = curve.StartDerivative;
        var c = chord.Scale(3).Subtract(b.Scale(2)).Subtract(curve.EndDerivative);
        var d = chord.Scale(-2).Add(b).Add(curve.EndDerivative);
        var pb = Dot(b.X, b.Y, b.Z, axis);
        var pc = Dot(c.X, c.Y, c.Z, axis);
        var pd = Dot(d.X, d.Y, d.Z, axis);
        if (pb.Value == 0 && pc.Value == 0 && pd.Value == 0 && pb.Error == 0 && pc.Error == 0 && pd.Error == 0)
            return;
        var lo = range.Min;
        var hi = range.Max;
        var h = hi - lo;
        var e0 = h * (pb.Value + lo * (2 * pc.Value + 3 * pd.Value * lo));
        var e1 = h * h * (2 * pc.Value + 6 * pd.Value * lo);
        var e2 = h * h * h * (3 * pd.Value);
        double[] values = [e0, e0 + .5 * e1, e0 + e1 + e2];
        var u = Math.Max(Math.Abs(lo), Math.Abs(hi));
        var scale = u * (Math.Abs(pb.Value) + u * (Math.Abs(pc.Value) + u * Math.Abs(pd.Value)));
        var startError = u * (pb.Error + u * (pc.Error + u * pd.Error));
        var error = Gamma(12) * DerivativeBound(Math.Abs(pb.Value), Math.Abs(pc.Value), Math.Abs(pd.Value)) +
            DerivativeBound(pb.Error, pc.Error, pd.Error) * (1 + Gamma(16));
        var projected = new Coefficient[4];
        projected[0] = new(lo * (pb.Value + lo * (pc.Value + lo * pd.Value)), Gamma(8) * scale + startError * (1 + Gamma(8)));
        var numerator = new Coefficient[3];
        for (var i = 0; i < values.Length; i++)
        {
            var value = values[i];
            numerator[i] = new(value, error);
            var previous = projected[i];
            projected[i + 1] = new(previous.Value + value / 3,
                (previous.Error + error / 3 + Gamma(2) * (Math.Abs(previous.Value) + Math.Abs(value) / 3)) * (1 + Gamma(4)));
        }
        var weights = Enumerable.Repeat(new Coefficient(1, 0), 4).ToArray();
        var subdivisions = 0;
        AddIsolatedStations(new(lo, hi, numerator, 1, scale, projected, weights), range,
            parameter => include(Evaluate(curve, parameter)), ref subdivisions, token);

        double DerivativeBound(double a, double b, double c)
        {
            var width = Math.Abs(h);
            return width * (a + u * (2 * b + 3 * c * u)) + width * width * (2 * b + 6 * c * u) +
                width * width * width * 3 * c;
        }
    }

    private static void AddIsolatedStations(Piece piece, ParameterInterval range, Action<double> include,
        ref int subdivisions, CancellationToken token)
    {
        if (!(double.IsFinite(piece.Scale) && piece.MinimumWeight > 0 && double.IsFinite(piece.MinimumWeight)))
            throw new ArithmeticException("A directional derivative has a nonfinite coefficient or invalid weight bound.");
        var stack = new Stack<Node>();
        stack.Push(new(0, 1, piece.Numerator, piece.X, piece.W, 0));
        while (stack.TryPop(out var node))
        {
            var ta = At(node.Start);
            var tb = At(node.End);
            if (tb < range.Min || ta > range.Max)
                continue;
            if (!node.Numerator.All(value => value.IsFinite) || !node.X.All(value => value.IsFinite) ||
                !node.W.All(value => value.IsFinite))
                throw new ArithmeticException("A directional derivative enclosure is nonfinite.");
            if (node.Numerator.All(value => value.Value > value.Error) || node.Numerator.All(value => value.Value < -value.Error))
                continue;
            var big = node.Numerator.Max(value => Math.Abs(value.Value));
            var error = node.Numerator.Max(value => value.Error);
            var change = (node.End - node.Start) * ((big + error) / piece.MinimumWeight) / piece.MinimumWeight * (1 + Gamma(6));
            var midT = .5 * ta + .5 * tb;
            var zero = node.Numerator.All(value => Math.Abs(value.Value) <= value.Error);
            if (change <= Epsilon * piece.Scale || zero && HullIsFlat(node.X, node.W, piece.Scale) || midT <= ta || midT >= tb)
            {
                // Projection rounding can hide a larger displacement transverse to the axis.
                // Prefer a bracketed stationary witness on a tie, then retain both native bounds.
                var start = node.Numerator[0];
                var end = node.Numerator[^1];
                if (Math.Abs(end.Value) <= end.Error && Math.Abs(start.Value) > start.Error)
                    include(Math.Clamp(tb, range.Min, range.Max));
                else if (Math.Sign(start.Value) != Math.Sign(end.Value) && double.IsFinite(start.Value - end.Value))
                {
                    var fraction = start.Value / (start.Value - end.Value);
                    include(Math.Clamp(double.Lerp(ta, tb, fraction), range.Min, range.Max));
                }
                include(Math.Clamp(ta, range.Min, range.Max));
                include(Math.Clamp(tb, range.Min, range.Max));
                continue;
            }
            if (node.Depth >= MaximumDepth)
                throw new ArithmeticException("A directional turning point could not be isolated within the depth limit.");
            subdivisions++;
            if (subdivisions % CancellationPoll == 0)
                token.ThrowIfCancellationRequested();
            if (subdivisions > MaximumNodes)
                throw new ArithmeticException("Directional turning points exceed the subdivision work limit.");
            var (nl, nr) = Halve(node.Numerator);
            var (xl, xr) = Halve(node.X);
            var (wl, wr) = Halve(node.W);
            var mid = .5 * (node.Start + node.End);
            stack.Push(new(mid, node.End, nr, xr, wr, node.Depth + 1));
            stack.Push(new(node.Start, mid, nl, xl, wl, node.Depth + 1));
        }

        double At(double s) => s >= 1 ? piece.End : piece.Start + s * (piece.End - piece.Start);
    }

    private static (Coefficient[] Left, Coefficient[] Right) Halve(Coefficient[] coefficients)
    {
        var work = (Coefficient[])coefficients.Clone();
        var count = coefficients.Length;
        var left = new Coefficient[count];
        var right = new Coefficient[count];
        for (var r = 0; r < count; r++)
        {
            var live = count - r;
            left[r] = work[0];
            right[live - 1] = work[live - 1];
            for (var i = 0; i < live - 1; i++)
            {
                var a = work[i];
                var b = work[i + 1];
                var middle = .5 * (a.Value + b.Value);
                var error = (.5 * (a.Error + b.Error) + Gamma(1) * Math.Abs(middle)) * (1 + Gamma(3));
                work[i] = new(middle, error);
            }
        }
        return (left, right);
    }

    private static bool HullIsFlat(Coefficient[] x, Coefficient[] w, double scale)
    {
        var lo = double.PositiveInfinity;
        var hi = double.NegativeInfinity;
        var pointError = 0d;
        for (var i = 0; i < x.Length; i++)
        {
            var weight = w[i];
            if (!(weight.Value > weight.Error))
                return false;
            var point = x[i].Value / weight.Value;
            var error = ((x[i].Error + Math.Abs(point) * weight.Error) / (weight.Value - weight.Error) +
                Gamma(1) * Math.Abs(point)) * (1 + Gamma(8));
            if (!(double.IsFinite(point) && double.IsFinite(error)))
                return false;
            lo = Math.Min(lo, point);
            hi = Math.Max(hi, point);
            pointError = Math.Max(pointError, error);
        }
        var spread = (hi - lo) * (1 + Gamma(3));
        return double.IsFinite(spread) && spread <= 2 * pointError + Epsilon * scale;
    }

    private static Coefficient Project(Interval x, Interval y, Interval z, double weight, Point3d origin, Vector3d axis)
    {
        return Dot(x.TightSubtract(((Interval)origin.X).TightMultiply(weight)),
            y.TightSubtract(((Interval)origin.Y).TightMultiply(weight)),
            z.TightSubtract(((Interval)origin.Z).TightMultiply(weight)), axis);
    }

    private static Coefficient Dot(Interval x, Interval y, Interval z, Vector3d axis)
    {
        // The projection is recentered before the interval dot, so a large common position cannot mask small variation.
        var px = Multiply(x, axis.X);
        var py = Multiply(y, axis.Y);
        var pz = Multiply(z, axis.Z);
        var sum = Widen(px.Low + py.Low, px.High + py.High);
        var value = Widen(sum.Low + pz.Low, sum.High + pz.High);
        if (!value.IsFinite)
            return new(double.NaN, double.NaN);
        var middle = .5 * (value.Low + value.High);
        var error = Math.Max(value.High - middle, middle - value.Low);
        // Native cad-geom interval::round_up widens by this relative and absolute error allowance.
        return new(middle, error + Widening(error));

        static Interval Multiply(Interval value, double scalar)
        {
            var first = value.Low * scalar;
            var last = value.High * scalar;
            return Widen(Math.Min(first, last), Math.Max(first, last));
        }

        static Interval Widen(double low, double high) => new(low - Widening(low), high + Widening(high));
        static double Widening(double value) => Math.Abs(value) * 2.3e-16 + 1e-300;
    }

    private static double Gamma(int operations) => CertifiedGeometry.Gamma(operations);

    private static double Binomial(int n, int k)
    {
        k = Math.Min(k, n - k);
        UInt128 value = 1;
        for (var i = 0; i < k; i++)
            value = value * (uint)(n - i) / (uint)(i + 1);
        return (double)value;
    }

    private readonly record struct Coefficient(double Value, double Error)
    {
        internal bool IsFinite => double.IsFinite(Value) && double.IsFinite(Error) && Error >= 0;
    }

    private readonly record struct Piece(double Start, double End, Coefficient[] Numerator, double MinimumWeight,
        double Scale, Coefficient[] X, Coefficient[] W);

    private readonly record struct Node(double Start, double End, Coefficient[] Numerator, Coefficient[] X,
        Coefficient[] W, int Depth);
}
