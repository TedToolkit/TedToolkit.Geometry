// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the validation shortcut in nurbs/b_spline_curve/p3.rs::{span_bounds, enclosed_bounds} and nurbs/curve_enclosure.rs::curve_derivs_over_centred.

namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    internal (double Speed, double Radius)? ReadBezierRegularityBounds(CancellationToken cancellationToken)
    {
        if (Degree is not (1 or 2) || (_controlPoints.Length - 1) % Degree != 0 ||
            _knots[0] != _knots[Degree] || _knots[^1] != _knots[_controlPoints.Length])
            return null;

        var minimumSpeed = double.PositiveInfinity;
        var minimumRadius = double.PositiveInfinity;
        for (var span = Degree; span < _controlPoints.Length; span += Degree)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var from = _knots[span];
            var to = _knots[span + 1];
            var width = ((RoundedInterval)to).TightSubtract(from);
            if (!(width.IsFinite && width.Low > 0) || Degree == 2 && _knots[span + 2] != to)
                return null;

            var first = span - Degree;
            var a = _controlPoints[first];
            var b = _controlPoints[first + 1];
            var c = Degree == 2 ? _controlPoints[first + 2] : b;
            var ab = Difference(b, a);
            var ac = Difference(c, a);
            var bc = Difference(c, b);
            var scale = Math.Max(Magnitude(ab), Math.Max(Magnitude(ac), Magnitude(bc)));
            if (!(scale > 0 && double.IsFinite(scale)))
                return null;
            ab = ScaleDown(ab, scale);
            ac = ScaleDown(ac, scale);
            bc = ScaleDown(bc, scale);

            var wa = _weights.Length == 0 ? 1 : _weights[first];
            var wb = _weights.Length == 0 ? 1 : _weights[first + 1];
            var wc = Degree == 1 || _weights.Length == 0 ? wb : _weights[first + 2];
            var weightScale = Math.Max(wa, Math.Max(wb, wc));
            var w0 = ((RoundedInterval)wa).TightDivide(weightScale);
            var w1 = ((RoundedInterval)wb).TightDivide(weightScale);
            var w2 = ((RoundedInterval)wc).TightDivide(weightScale);
            if (!(w0.IsFinite && w1.IsFinite && w2.IsFinite && Math.Min(w0.Low, Math.Min(w1.Low, w2.Low)) > 0))
                return null;

            var firstPair = w0.TightMultiply(w1);
            double numerator;
            var radius = double.PositiveInfinity;
            if (Degree == 1)
                numerator = firstPair.TightMultiply(ab.Length()).Low;
            else
            {
                var direction = new RoundedVector3d(c.OffsetFrom(a).Divide(scale));
                var directionLength = direction.Length().High;
                // Project the quadratic hodograph's Bernstein controls onto one fixed
                // direction. A positive projection bounds the whole convex hull away from zero.
                var firstProjection = (ab * firstPair.TightMultiply(2)).Dot(direction).Low;
                var middleProjection = (ac * w0.TightMultiply(w2)).Dot(direction).Low;
                var lastProjection = (bc * w1.TightMultiply(w2).TightMultiply(2)).Dot(direction).Low;
                var projection = Math.Min(firstProjection, Math.Min(middleProjection, lastProjection));
                if (!(directionLength > 0 && double.IsFinite(directionLength) && projection > 0 && double.IsFinite(projection)))
                    return null;
                numerator = ((RoundedInterval)projection).TightDivide(directionLength).Low;

                var turn = ab.Cross(bc).Length();
                if (turn.High != 0)
                {
                    // |C' x C''| = 4 w0 w1 w2 |AB x BC| / W^3 in the span's own parameter.
                    // The common largest weight is one. The smallest bounds W from below.
                    var weightedSpeed = ((RoundedInterval)numerator).TightMultiply(Math.Min(w0.Low, Math.Min(w1.Low, w2.Low)));
                    var cubed = weightedSpeed.TightMultiply(weightedSpeed).TightMultiply(weightedSpeed);
                    var denominator = firstPair.TightMultiply(w2).TightMultiply(turn).TightMultiply(4).High;
                    var radiusBound = cubed.TightMultiply(scale).TightDivide(denominator);
                    radius = radiusBound.IsFinite ? Math.Max(0, radiusBound.Low) : 0;
                }
            }

            var speed = ((RoundedInterval)numerator).TightDivide(width).TightMultiply(scale);
            if (!(speed.IsFinite && speed.Low > 0))
                return null;
            minimumSpeed = Math.Min(minimumSpeed, speed.Low);
            minimumRadius = Math.Min(minimumRadius, radius);
        }
        return (minimumSpeed, minimumRadius);

        static RoundedVector3d Difference(Point3d end, Point3d start) => new(
            ((RoundedInterval)end.X).TightSubtract(start.X), ((RoundedInterval)end.Y).TightSubtract(start.Y),
            ((RoundedInterval)end.Z).TightSubtract(start.Z));

        static double Magnitude(RoundedVector3d vector) => Math.Max(vector.X.Magnitude, Math.Max(vector.Y.Magnitude, vector.Z.Magnitude));

        static RoundedVector3d ScaleDown(RoundedVector3d vector, double scale) =>
            new(vector.X.TightDivide(scale), vector.Y.TightDivide(scale), vector.Z.TightDivide(scale));
    }

    private static bool BezierBoundClears(double bound, double threshold) =>
        bound > ((RoundedInterval)threshold).TightMultiply(1.000000001).High;

    // The global searches remain the fallback. Only a proof on every nonempty span
    // can discharge a validation test. The speed and radius goals belong to different
    // callers (a trim's radius may use its owner's metric).
    internal (double Speed, double Radius)? ReadEnclosedRegularityBounds(ParameterInterval domain,
        double speedGoal, double radiusGoal, CancellationToken cancellationToken)
    {
        const int maximumDegree = 32;
        const int maximumPieces = 8;
        cancellationToken.ThrowIfCancellationRequested();
        if (Degree >= maximumDegree || !(double.IsFinite(domain.Min) && double.IsFinite(domain.Max) && domain.Min < domain.Max))
            return null;

        var speed = double.PositiveInfinity;
        var radius = double.PositiveInfinity;
        var any = false;
        for (var span = Degree; span < _controlPoints.Length; span++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var a = Math.Max(_knots[span], domain.Min);
            var b = Math.Min(_knots[span + 1], domain.Max);
            if (a >= b)
                continue;

            for (var parts = 1; ; parts *= 2)
            {
                var pieceSpeed = double.PositiveInfinity;
                var pieceRadius = double.PositiveInfinity;
                for (var i = 0; i < parts; i++)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    var from = i == 0 ? a : a + (b - a) * i / parts;
                    var to = i + 1 == parts ? b : a + (b - a) * (i + 1) / parts;
                    if (ReadSpanRegularity(span, from, to) is not { } piece)
                    {
                        pieceSpeed = 0;
                        break;
                    }
                    pieceSpeed = Math.Min(pieceSpeed, piece.Speed);
                    pieceRadius = Math.Min(pieceRadius, piece.Radius);
                }
                if (parts < maximumPieces && !(EnclosureClears(pieceSpeed, speedGoal) && EnclosureClears(pieceRadius, radiusGoal)))
                    continue;
                if (!(pieceSpeed > 0))
                    return null;
                speed = Math.Min(speed, pieceSpeed);
                radius = Math.Min(radius, pieceRadius);
                any = true;
                break;
            }
        }
        return any ? (speed, radius) : null;
    }

    private static bool EnclosureClears(double bound, double goal) => bound >= goal * (1 + 1e-9);

    private (double Speed, double Radius)? ReadSpanRegularity(int span, double from, double to)
    {
        var middle = .5 * (from + to);
        if (!(from <= middle && middle <= to && double.IsFinite(middle)))
            return null;

        // Homogeneous derivatives at the midpoint. The shared basis evaluator
        // rounds knot differences outwards, including at multiple knots.
        var basis = SplineBasis.ReadRoundedDerivatives(_knots, Degree, span, middle);
        Span<RoundedVector3d> numerator = stackalloc RoundedVector3d[Degree + 1];
        Span<RoundedInterval> denominator = stackalloc RoundedInterval[Degree + 1];
        for (var d = 0; d <= Degree; d++)
        {
            var point = default(RoundedVector3d);
            var weight = default(RoundedInterval);
            for (var j = 0; j <= Degree; j++)
            {
                var index = span - Degree + j;
                var w = _weights.Length == 0 ? 1 : _weights[index];
                point += new RoundedVector3d(_controlPoints[index]) * (RoundedInterval)w * basis[d, j];
                weight += basis[d, j] * w;
            }
            numerator[d] = point;
            denominator[d] = weight;
        }

        // Subtract a fixed point times W before dividing. It leaves both
        // derivatives unchanged and keeps the rational boxes local.
        if (from < to)
        {
            var w = Mid(denominator[0]);
            var o = numerator[0];
            var origin = new Point3d(Mid(o.X) / w, Mid(o.Y) / w, Mid(o.Z) / w);
            if (origin.IsFinite)
            {
                var shift = new RoundedVector3d(origin);
                for (var d = 0; d <= Degree; d++)
                    numerator[d] -= shift * denominator[d];
            }
        }

        // On a fixed knot piece the homogeneous Taylor series terminates
        // exactly at Degree. Recover C, C' and C'' by the quotient rule.
        var dt = new RoundedInterval(from, to) - middle;
        Span<RoundedVector3d> curve = stackalloc RoundedVector3d[3];
        Span<RoundedInterval> weights = stackalloc RoundedInterval[3];
        for (var d = 0; d <= 2; d++)
        {
            var a = default(RoundedVector3d);
            var b = default(RoundedInterval);
            RoundedInterval power = 1;
            var factorial = 1d;
            for (var j = d; j <= Degree; j++)
            {
                if (j > d)
                {
                    power *= dt;
                    factorial *= j - d;
                }
                var coefficient = power * ((RoundedInterval)1 / factorial);
                a += numerator[j] * coefficient;
                b += denominator[j] * coefficient;
            }
            weights[d] = b;
            if (!(weights[0].IsFinite && weights[0].Low > 0))
                return null;
            if (d >= 1)
                a -= curve[d - 1] * (d * weights[1]);
            if (d == 2)
                a -= curve[0] * weights[2];
            curve[d] = a / weights[0];
        }

        var speed = curve[1].Length().Low;
        if (!(speed > 0 && double.IsFinite(speed)))
            return null;
        var turn = curve[1].Cross(curve[2]).Length().High;
        if (turn == 0)
            return (speed, double.PositiveInfinity);

        RoundedInterval s = speed;
        var radius = double.IsFinite(turn) ? (s * s * s / turn).Low : 0;
        return (speed, double.IsNaN(radius) ? 0 : Math.Max(0, radius));

        static double Mid(RoundedInterval x) => .5 * (x.Low + x.High);
    }
}
