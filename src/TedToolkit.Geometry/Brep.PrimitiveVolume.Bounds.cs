// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the rational control-net bounds in topology/brep/primitive_outward.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private readonly record struct PrimitiveChart(Interval Slope, Interval KnotDrift);

    private readonly record struct PrimitiveBounds(Interval Position, Interval U, Interval V,
        Interval TemplateU, Interval TemplateV, Interval PositionError, Interval UError, Interval VError)
    {
        internal PrimitiveBounds Scale(Interval scale) =>
            new(Position.TightMultiply(scale), U.TightMultiply(scale), V.TightMultiply(scale),
                TemplateU.TightMultiply(scale), TemplateV.TightMultiply(scale), PositionError.TightMultiply(scale),
                UError.TightMultiply(scale), VError.TightMultiply(scale));
    }

    private static bool TryReadPrimitiveChart(ReadOnlySpan<double> knots, int degree, int count, out PrimitiveChart chart)
    {
        chart = default;
        if (degree <= 0 || count <= degree || (count - 1) % degree != 0)
            return false;
        var min = knots[0];
        var max = knots[^1];
        if (!(min < max) || knots[..(degree + 1)].IndexOfAnyExcept(min) >= 0 ||
            knots[count..].IndexOfAnyExcept(max) >= 0)
            return false;

        var width = ((Interval)max).TightSubtract(min);
        var spans = (count - 1) / degree;
        var previous = min;
        double smallest = double.PositiveInfinity;
        double drift = 0;
        for (var i = 1; i <= spans; i++)
        {
            var offset = i * degree + 1;
            var knot = knots[offset];
            if (!(previous < knot) || knots.Slice(offset, degree).IndexOfAnyExcept(knot) >= 0)
                return false;
            smallest = Math.Min(smallest, ((Interval)knot).TightSubtract(previous).Low);
            if (i != spans)
            {
                var stored = ((Interval)knot).TightSubtract(min).TightDivide(width);
                var uniform = ((Interval)i).TightDivide(spans);
                drift = Math.Max(drift, stored.TightSubtract(uniform).Magnitude);
            }
            previous = knot;
        }
        if (!(smallest > 0))
            return false;
        var slope = ((Interval)(2d * degree)).TightMultiply(width).TightDivide(smallest);
        chart = new(Upper(slope), drift);
        return slope.IsFinite && double.IsFinite(drift);
    }

    private static Interval UniformPrimitiveSlope(int count) => 2d * (count - 1);

    private static bool TryBoundPrimitiveNet(ReadOnlySpan<RoundedSplineControl> actual, ReadOnlySpan<RoundedSplineControl> template,
        Interval slopeU, Interval slopeV, out PrimitiveBounds bounds)
    {
        bounds = default;
        if (actual.Length != template.Length)
            return false;

        var (a, w, minW) = Magnitudes(actual);
        var (t, tw, minTw) = Magnitudes(template);
        if (!(minW > 0 && minTw > 0))
            return false;
        var deltaPosition = 0d;
        var deltaWeight = 0d;
        for (var i = 0; i < actual.Length; i++)
        {
            deltaPosition = Math.Max(deltaPosition, Magnitude(Difference(Weighted(actual[i]), Weighted(template[i]))));
            deltaWeight = Math.Max(deltaWeight, actual[i].Weight.TightSubtract(template[i].Weight).Magnitude);
        }
        var position = Upper(((Interval)a).TightDivide(minW));
        var ideal = Upper(((Interval)t).TightDivide(minTw));
        var error = Upper(((Interval)deltaPosition).TightAdd(ideal.TightMultiply(deltaWeight)).TightDivide(minW));
        var du = Derivative(a, w, minW, position, slopeU);
        var dv = Derivative(a, w, minW, position, slopeV);
        var tu = Derivative(t, tw, minTw, ideal, slopeU);
        var tv = Derivative(t, tw, minTw, ideal, slopeV);
        bounds = new(position, du, dv, tu, tv, error, DifferenceDerivative(slopeU, tu), DifferenceDerivative(slopeV, tv));
        return bounds.PositionError.IsFinite && bounds.UError.IsFinite && bounds.VError.IsFinite &&
            bounds.U.IsFinite && bounds.V.IsFinite;

        Interval DifferenceDerivative(Interval slope, Interval templateDerivative) =>
            Upper(((Interval)deltaPosition).TightAdd(error.TightMultiply(w)).TightAdd(ideal.TightMultiply(deltaWeight))
                .TightMultiply(slope).TightAdd(templateDerivative.TightMultiply(deltaWeight)).TightDivide(minW));

        static Interval Derivative(double a, double w, double minimum, Interval position, Interval slope) =>
            Upper(((Interval)a).TightAdd(position.TightMultiply(w)).TightMultiply(slope).TightDivide(minimum));
    }

    private static (double Position, double Weight, double MinimumWeight) Magnitudes(ReadOnlySpan<RoundedSplineControl> net)
    {
        double position = 0, weight = 0, minimum = double.PositiveInfinity;
        foreach (var point in net)
        {
            position = Math.Max(position, Magnitude(Weighted(point)));
            weight = Math.Max(weight, point.Weight.Magnitude);
            minimum = Math.Min(minimum, point.Weight.Low);
        }
        return (position, weight, minimum);
    }

    private static RoundedVector3d Weighted(RoundedSplineControl point) => new(point.X, point.Y, point.Z);

    private static double Magnitude(RoundedVector3d point) => ((Interval)point.X.Magnitude).TightAdd(point.Y.Magnitude)
        .TightAdd(point.Z.Magnitude).High;

    private static Interval Upper(Interval value) => value.High;
}
