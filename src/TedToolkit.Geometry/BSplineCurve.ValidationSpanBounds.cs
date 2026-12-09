// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the validation shortcut in nurbs/b_spline_curve/p3.rs::span_bounds.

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
}
