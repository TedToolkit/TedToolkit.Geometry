// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts recomposed, c1_quadratic and compose in solidcore/src/sweep/loft_sections/runs.rs.

namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    internal readonly record struct LoftSpanEnd(double Slope, bool FlattenWeight);

    // The map N/D must be increasing over the whole original span. An inconclusive certificate
    // lets the caller retain the original parameterization rather than changing the traced curve.
    internal BSplineCurve[]? RecomposeLoftSpan(ReadOnlySpan<double> splits, LoftSpanEnd? start, LoftSpanEnd? end)
    {
        if (Degree > 8 || ControlPoints.Length != Degree + 1 || !IsClamped || splits.Length > 2 ||
            !start.HasValue && !end.HasValue)
            return null;

        Span<double> stations = stackalloc double[splits.Length + 2];
        stations[0] = 0;
        stations[^1] = 1;
        splits.CopyTo(stations[1..]);
        for (var i = 1; i < stations.Length; i++)
            if (!(stations[i] > stations[i - 1] && stations[i] <= 1))
                return null;

        var a = start ?? new(1, false);
        var b = end ?? new(1, false);
        var weightSlope0 = MapWeightSlope(a, atStart: true);
        var weightSlope1 = MapWeightSlope(b, atStart: false);
        double[][] numerator;
        double[][] denominator;
        if (splits.IsEmpty)
        {
            if (start.HasValue == end.HasValue)
                return null;
            var middle = start.HasValue ? a.Slope / 2 : 1 - (b.Slope + weightSlope1) / 2;
            numerator = [[0, middle, 1]];
            denominator = [[1, 1 + (start.HasValue ? weightSlope0 : -weightSlope1) / 2, 1]];
        }
        else
        {
            numerator = C1LoftQuadratics(stations, 0, 1, a.Slope, b.Slope + weightSlope1);
            denominator = C1LoftQuadratics(stations, 1, 1, weightSlope0, weightSlope1);
        }

        var result = new BSplineCurve[numerator.Length];
        for (var i = 0; i < result.Length; i++)
        {
            if (ComposeLoftBezier(numerator[i], denominator[i]) is not { } composed)
                return null;
            var lower = double.Lerp(DomainStart, DomainEnd, stations[i]);
            var upper = double.Lerp(DomainStart, DomainEnd, stations[i + 1]);
            if (!(upper > lower))
                return null;
            result[i] = composed.Reparameterize(new(lower, upper));
        }
        return result;
    }

    private double MapWeightSlope(LoftSpanEnd adjustment, bool atStart)
    {
        if (!adjustment.FlattenWeight || _weights.Length == 0)
            return 0;
        var fraction = atStart ? (_weights[1] - _weights[0]) / _weights[0] :
            (_weights[^1] - _weights[^2]) / _weights[^1];
        return -adjustment.Slope * fraction;
    }

    private static double[][] C1LoftQuadratics(ReadOnlySpan<double> stations, double start, double end, double slope0, double slope1)
    {
        var firstWidth = stations[1] / 2;
        var lastWidth = (1 - stations[^2]) / 2;
        var middleWidth = stations[^2] - stations[1];
        var between = (end - start - slope0 * firstWidth - slope1 * lastWidth) / (firstWidth + middleWidth + lastWidth);
        var result = new double[stations.Length - 1][];
        var at = start;
        for (var i = 0; i < result.Length; i++)
        {
            var halfWidth = (stations[i + 1] - stations[i]) / 2;
            var before = i == 0 ? slope0 : between;
            var after = i == result.Length - 1 ? slope1 : between;
            var next = i == result.Length - 1 ? end : at + halfWidth * (before + after);
            result[i] = [at, at + halfWidth * before, next];
            at = next;
        }
        return result;
    }

    private BSplineCurve? ComposeLoftBezier(double[] numerator, double[] denominator)
    {
        for (var i = 0; i < 3; i++)
            if (!double.IsFinite(numerator[i]) || !(denominator[i] > 0 && double.IsFinite(denominator[i])))
                return null;
        Span<RoundedInterval> n = [numerator[0], numerator[1], numerator[2]];
        Span<RoundedInterval> d = [denominator[0], denominator[1], denominator[2]];
        if (!((n[1] * d[0] - n[0] * d[1]).Low > 0 &&
              (n[2] * d[0] - n[0] * d[2]).Low > 0 &&
              (n[2] * d[1] - n[1] * d[2]).Low > 0))
            return null;

        Span<RoundedInterval> complement = [d[0] - n[0], d[1] - n[1], d[2] - n[2]];
        var basis = RoundedBernstein.ComposeBasis(n, complement, Degree);
        var degree = 2 * Degree;
        var controls = new Point3d[degree + 1];
        var polynomial = _weights.Length == 0 && denominator.All(value => value == 1);
        var weights = polynomial ? [] : new double[degree + 1];
        var scale = _weights.Length == 0 ? 1 : _weights.Max();
        for (var i = 0; i < controls.Length; i++)
        {
            var point = default(Vector3d);
            var weight = 0d;
            for (var j = 0; j < _controlPoints.Length; j++)
            {
                var factor = double.Lerp(basis[j][i].Low, basis[j][i].High, .5);
                if (_weights.Length != 0)
                    factor *= _weights[j] / scale;
                point = point.Add(_controlPoints[j].OffsetFrom(default).Scale(factor));
                weight += factor;
            }
            controls[i] = point.Divide(weight).AsPoint();
            if (!(weight > 0 && double.IsFinite(weight)) || !controls[i].IsFinite)
                return null;
            if (!polynomial)
            {
                weights[i] = weight * scale;
                if (!(weights[i] > 0 && double.IsFinite(weights[i])))
                    return null;
            }
        }
        return FromControlNet(degree, controls, BernsteinPolynomial.UnitKnots(controls.Length), weights);
    }
}
