// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the UV trim replacement in SolidCore's topology/edge.rs after selecting a covering chart.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private static BSplineCurve MapProjectiveTrim(BSplineCurve curve, FaceChartMap map, CancellationToken cancellationToken)
    {
        var pieces = new List<BSplineCurve>();
        var start = curve.DomainStart;
        foreach (var knot in curve.Knots)
        {
            if (knot <= start || knot > curve.DomainEnd)
                continue;
            cancellationToken.ThrowIfCancellationRequested();
            pieces.Add(MapProjectiveTrimSpan(curve, new(start, knot), map));
            start = knot;
        }
        return JoinConsecutiveClampedSpans(pieces.ToArray());
    }

    private static BSplineCurve MapProjectiveTrimSpan(BSplineCurve source, ParameterInterval range, FaceChartMap map)
    {
        var span = source.Extract(range);
        var points = span.ControlPoints;
        var size = points.Length;
        var nu = new Interval[size];
        var nv = new Interval[size];
        var du = new Interval[size];
        var dv = new Interval[size];
        var fixedX = true;
        var fixedY = true;
        for (var i = 0; i < size; i++)
        {
            var point = points[i];
            var weight = span.Weights.IsEmpty ? 1 : span.Weights[i];
            var (u, v) = map.SwapInput ? (point.Y, point.X) : (point.X, point.Y);
            (nu[i], du[i]) = MapProjectiveCoordinate(u, weight, map.Source.U, map.Target.U, map.ReverseU, map.ProjectiveRateU);
            (nv[i], dv[i]) = MapProjectiveCoordinate(v, weight, map.Source.V, map.Target.V, map.ReverseV, map.ProjectiveRateV);
            fixedX &= point.X == points[0].X;
            fixedY &= point.Y == points[0].Y;
        }
        var (fixedU, fixedV) = map.SwapInput ? (fixedY, fixedX) : (fixedX, fixedY);
        // Combine the two rational coordinates in a single homogeneous curve.
        var uValues = RoundedBernstein.Product(nu, dv);
        var vValues = RoundedBernstein.Product(nv, du);
        var denominator = RoundedBernstein.Product(du, dv);
        var degree = denominator.Length - 1;
        var controls = new Point3d[degree + 1];
        var weights = new double[controls.Length];
        var atStart = map.Map(source.Evaluate(range.Min));
        var atEnd = map.Map(source.Evaluate(range.Max,
            source.HasPointQueryBreak(range.Max) ? SplineKnotSide.Left : SplineKnotSide.Right));
        var (uFixedValue, vFixedValue) = map.SwapOutput ? (atStart.Y, atStart.X) : (atStart.X, atStart.Y);
        for (var i = 0; i < controls.Length; i++)
        {
            var weight = denominator[i];
            if (!(weight.Low > 0) || !weight.IsFinite)
                throw new ArithmeticException("The mapped trim has an unresolved projective denominator.");
            weights[i] = double.Lerp(weight.Low, weight.High, .5);
            var u = fixedU ? uFixedValue : Midpoint(uValues[i].TightDivide(weight));
            var v = fixedV ? vFixedValue : Midpoint(vValues[i].TightDivide(weight));
            controls[i] = map.SwapOutput ? new(v, u, 0) : new(u, v, 0);
        }
        // Use the same evaluated vertex on both sides of a continuous input knot.
        controls[0] = atStart;
        controls[^1] = atEnd;
        var knots = new double[2 * controls.Length];
        knots.AsSpan(0, controls.Length).Fill(range.Min);
        knots.AsSpan(controls.Length).Fill(range.Max);
        return BSplineCurve.FromControlNet(degree, controls, knots, weights);

        static double Midpoint(Interval value) => value.IsFinite ? double.Lerp(value.Low, value.High, .5) :
            throw new ArithmeticException("A mapped trim control cannot be represented.");
    }

    private static (Interval Numerator, Interval Denominator) MapProjectiveCoordinate(double coordinate, double weight,
        ParameterInterval source, ParameterInterval target, bool reversed, double? rate)
    {
        var low = ((Interval)source.Max).TightSubtract(coordinate);
        var high = ((Interval)coordinate).TightSubtract(source.Min);
        var a = (reversed ? high : low).TightMultiply(weight);
        var b = (reversed ? low : high).TightMultiply(weight).TightMultiply(rate ?? 1);
        return (a.TightMultiply(target.Min).TightAdd(b.TightMultiply(target.Max)), a.TightAdd(b));
    }
}
