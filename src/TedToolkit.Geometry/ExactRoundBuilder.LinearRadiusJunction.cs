// Uses the two adjacent law-radius envelopes of SolidCore WR-300. See NOTICE.

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private sealed class LinearRadiusJunctionFit(PerimeterEdgeRound before, PerimeterEdgeRound after, Point3d corner, double tolerance)
    {
        private double _height;
        private double _endX;
        private double _endY;
        private double _topX;
        private double _topY;
        private Vector3d _xBasis;
        private Vector3d _yBasis;
        private Vector3d _depthBasis;
        private double _highX;
        private JunctionEquation _left;
        private JunctionEquation _right;

        public bool TryBuild(out PerimeterRoundJoin? join)
        {
            join = default;
            var xNormal = after.SideNormal;
            var yNormal = before.SideNormal;
            var depthNormal = before.TopNormal;
            var determinant = xNormal.Dot(yNormal.Cross(depthNormal));
            if (!(Math.Abs(determinant) > AngularRoundoff))
                return false;
            // The junction chart uses signed distances to the two side planes
            // and the common face. These dual vectors lift it to model space.
            _xBasis = yNormal.Cross(depthNormal).Divide(determinant);
            _yBasis = depthNormal.Cross(xNormal).Divide(determinant);
            _depthBasis = xNormal.Cross(yNormal).Divide(determinant);
            var alongBefore = before.Axis.Scale(-1);
            var widthBefore = alongBefore.Dot(_xBasis);
            var widthAfter = after.Axis.Dot(_yBasis);
            if (!(widthBefore > 0 && widthAfter > 0) ||
                !ReadEquation(before, before.EndRadius, -1, widthBefore, alongBefore.Dot(_yBasis), alongBefore.Dot(_depthBasis), out _left) ||
                !ReadEquation(after, after.StartRadius, 1, widthAfter, after.Axis.Dot(_xBasis), after.Axis.Dot(_depthBasis), out _right))
                return false;
            var crossing = 1 - _left.CrossSlope * _right.CrossSlope;
            if (!(crossing > AngularRoundoff))
                return false;
            // For two laws starting from zero at the corner, the positive depth
            // terms and subunit coupling product leave only the common tip.
            if (before.EndRadius == 0 && after.StartRadius == 0)
                return true;
            _topX = (_right.Radius + _right.CrossSlope * _left.Radius) / crossing;
            _topY = (_left.Radius + _left.CrossSlope * _right.Radius) / crossing;
            if (!(_topX > tolerance && _topY > tolerance))
                return false;
            var limit = 0d;
            foreach (var point in before.Band.Surface.ControlPoints)
                limit = Math.Max(limit, point.OffsetFrom(corner).Dot(xNormal));
            _highX = Math.Sqrt(limit);

            var depth0 = _left.Radius / _left.DepthFactor;
            var depth1 = _right.Radius / _right.DepthFactor;
            var roundoff = 128 * (Math.BitIncrement(1) - 1) * Math.Max(depth0, depth1);
            var wider = Math.Abs(depth0 - depth1) <= roundoff ? 0 : depth1.CompareTo(depth0);
            _height = Math.Sqrt(Math.Max(depth0, depth1));
            if (wider < 0)
            {
                _height = BoxRoundEndFit.Bisect(0, _height, h =>
                    _right.DepthFactor * h * h - _right.Radius - _right.CrossSlope * Square(_left.AtHeight(h, 0)));
                _endY = _left.AtHeight(_height, 0);
            }
            else if (wider > 0)
            {
                _height = BoxRoundEndFit.Bisect(0, _height, h =>
                    _left.DepthFactor * h * h - _left.Radius - _left.CrossSlope * Square(_right.AtHeight(h, 0)));
                _endX = _right.AtHeight(_height, 0);
            }
            if (!(_height > 0 && double.IsFinite(_height)) ||
                !new RoundJunctionFit(before.Band.Surface, after.Band.Surface, corner, tolerance, Sample).TryBuild(out var curves))
                return false;

            join = new PerimeterRoundJoin(curves.Edge, curves.FirstTrim, curves.SecondTrim, wider);
            return true;

            static bool ReadEquation(PerimeterEdgeRound band, double radius, int orientation, double axisWidth, double axisInset,
                double axisDepth, out JunctionEquation equation)
            {
                equation = default;
                var factor = 1 - band.Cosine;
                var slope = orientation * band.StartSlope;
                // On a skew perimeter the edge station depends on both side distances.
                // Move the own-side contribution to the left and normalize its quadratic term.
                var insetFactor = 1 - factor * slope * axisInset;
                var depthFactor = 1 - factor * slope * axisDepth;
                if (!(insetFactor > AngularRoundoff && depthFactor > 0))
                    return false;
                var diagonal = Math.Sqrt(2 * (1 + band.Cosine) * (1 + band.Shape * slope * slope));
                equation = new(factor * radius / insetFactor, factor * slope * axisWidth / insetFactor,
                    depthFactor / insetFactor, diagonal / insetFactor);
                return true;
            }
        }

        private JunctionSample Sample(double t)
        {
            // Use square roots of all three inward coordinates. In this chart the
            // two envelope equations and their tangent are regular at both rails.
            var h = _height * (1 - t);
            double p, q;
            if (t == 0)
                (p, q) = (_endX, _endY);
            else if (t == 1)
                (p, q) = (Math.Sqrt(_topX), Math.Sqrt(_topY));
            else
                (p, q) = Solve(h);
            var first = 2 * q + _left.Diagonal * h;
            var second = 2 * p + _right.Diagonal * h;
            var coupling0 = 2 * _left.CrossSlope * p;
            var coupling1 = 2 * _right.CrossSlope * q;
            var rhs0 = (_left.Diagonal * q + 2 * _left.DepthFactor * h) * _height;
            var rhs1 = (_right.Diagonal * p + 2 * _right.DepthFactor * h) * _height;
            var determinant = first * second - coupling0 * coupling1;
            if (!(determinant > 0 && double.IsFinite(determinant)))
                throw new ArithmeticException("The two variable round envelopes do not have a regular junction.");
            var dp = (coupling1 * rhs0 + first * rhs1) / determinant;
            var dq = (second * rhs0 + coupling0 * rhs1) / determinant;
            var x = t == 1 ? _topX : p * p;
            var y = t == 1 ? _topY : q * q;
            var dx = 2 * p * dp;
            var dy = 2 * q * dq;
            var point = _xBasis.Scale(x).Add(_yBasis.Scale(y)).Add(_depthBasis.Scale(h * h)).AsPoint();
            var derivative = _xBasis.Scale(dx).Add(_yBasis.Scale(dy)).Add(_depthBasis.Scale(-2 * h * _height));
            var v = q / (q + h);
            var w = p / (p + h);
            var beforeRate = (dq * h + q * _height) / Square(q + h);
            var afterRate = (dp * h + p * _height) / Square(p + h);
            var (u0, rate0) = Locate(before, point, derivative, v, beforeRate);
            var (u1, rate1) = Locate(after, point, derivative, w, afterRate);
            return new(point, derivative, new(v, u0, 0), new(beforeRate, rate0, 0), new(w, u1, 0), new(afterRate, rate1, 0));
        }

        private (double Station, double Rate) Locate(PerimeterEdgeRound band, Point3d point, Vector3d derivative, double v, double vRate)
        {
            var support = band.Band.Surface;
            var s0 = support.Evaluate(0, v).OffsetFrom(corner).Dot(band.Axis);
            var s1 = support.Evaluate(1, v).OffsetFrom(corner).Dot(band.Axis);
            var s = point.OffsetFrom(default).Dot(band.Axis);
            if (!(s1 > s0 && s >= s0 - tolerance && s <= s1 + tolerance))
                throw new ArithmeticException("The meeting point is outside the oblique end cuts.");
            var affine = Math.Clamp((s - s0) / (s1 - s0), 0, 1);
            var low = Weight(0);
            var high = Weight(3);
            var u = affine * low / ((1 - affine) * high + affine * low);
            var (_, du, dv) = support.EvaluateWithDerivatives(u, v);
            var rate = derivative.Subtract(dv.Scale(vRate)).Dot(band.Axis) / du.Dot(band.Axis);
            return (u, rate);

            double Weight(int i) => support.Weights[i] * Square(1 - v) + 2 * support.Weights[i + 1] * v * (1 - v) +
                support.Weights[i + 2] * v * v;
        }

        private (double X, double Y) Solve(double h)
        {
            var low = 0d;
            var high = _highX;
            var shiftedDepth = _left.DepthFactor * h * h;
            if (_left.CrossSlope > 0 && _left.Radius < shiftedDepth)
                low = Math.Sqrt((shiftedDepth - _left.Radius) / _left.CrossSlope);
            else if (_left.CrossSlope < 0)
                high = Math.Min(high, Math.Sqrt(Math.Max(0, (_left.Radius - shiftedDepth) / -_left.CrossSlope)));
            if (!(low < high && Residual(low) <= tolerance && Residual(high) >= -tolerance))
                throw new ArithmeticException("The law-radius junction leaves the adjacent source edges.");
            var x = BoxRoundEndFit.Bisect(low, high, Residual);
            return (x, Y(x));

            double Y(double p) => _left.AtHeight(h, p);
            double Residual(double p) => p * p + _right.Diagonal * p * h + _right.DepthFactor * h * h -
                _right.Radius - _right.CrossSlope * Square(Y(p));
        }

        private static double PositiveRoot(double value, double linear) =>
            value <= 0 ? 0 : 2 * value / (linear + double.Hypot(linear, 2 * Math.Sqrt(value)));

        private static double Square(double value) => value * value;

        private readonly record struct JunctionEquation(double Radius, double CrossSlope, double DepthFactor, double Diagonal)
        {
            public double AtHeight(double h, double across) =>
                PositiveRoot(Radius + CrossSlope * across * across - DepthFactor * h * h, Diagonal * h);
        }
    }
}
