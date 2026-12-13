// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts nurbs/srf_tool/{p2.rs::remove_one_knot,p3.rs::remove_knots_kept} for
// simple loft knots in a cubic skin with one transverse span.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    internal BSplineSurface ReduceNativeCuspSkin(ReadOnlySpan<double> railKnots, double tolerance)
    {
        const int degree = 3;
        const double noRemoval = 1e25;
        if (DegreeU != degree || DegreeV != 2 || _countV != 3 || railKnots.Length < 2 * (degree + 1))
            throw new ArgumentException("The native cusp skin has one quadratic section span and two cubic rails.");

        var rational = !_weights.AsSpan().IsEmpty;
        var knots = _knotsU.ToList();
        var points = new List<HomogeneousPoint3d[]>();
        for (var i = 0; i < ControlPointCountU; i++)
        {
            var row = new HomogeneousPoint3d[_countV];
            for (var v = 0; v < row.Length; v++)
            {
                var at = i * _countV + v;
                row[v] = HomogeneousPoint3d.FromCartesian(_controlPoints[at], rational ? _weights[at] : 1);
            }
            points.Add(row);
        }
        if (rational)
        {
            var minimumWeight = _weights.Min();
            var maximumPosition = _controlPoints.Max(static p => p.OffsetFrom(default).Length);
            tolerance = tolerance * minimumWeight / (1 + maximumPosition);
        }

        // The kept rail vector walks in source order, matching exact distinct
        // knot representatives. Its own repeated copies share the same mark.
        var values = Enumerable.Repeat(double.MaxValue, knots.Count).ToList();
        var accumulated = Enumerable.Repeat(0d, knots.Count).ToList();
        var kept = 0;
        while (kept < railKnots.Length && railKnots[kept] == knots[0])
            kept++;
        for (var r = degree + 1; r < points.Count; r++)
        {
            var first = r;
            while (r + 1 < points.Count && knots[r] == knots[r + 1])
                r++;
            while (kept + 1 < railKnots.Length && railKnots[kept] == railKnots[kept + 1])
                kept++;
            if (kept < railKnots.Length && railKnots[kept] == knots[r])
            {
                values[r] = noRemoval;
                kept++;
                continue;
            }
            if (first != r)
                throw new ArgumentException("A native cusp interpolation candidate must be a simple knot.");
            values[r] = ReadTrial(r).Error;
        }

        Span<double> maxima = stackalloc double[4];
        while (true)
        {
            var best = degree + 1;
            for (var i = best + 1; i < points.Count; i++)
                if (values[i] < values[best])
                    best = i;
            var error = values[best];
            if (error == double.MaxValue || error == noRemoval)
                break;

            // For degree three and multiplicity one, p+s is even and the
            // correction has the support of the single basis at r-2.
            var k = best - 2;
            SplineBasis.CubicSpanMaxima(System.Runtime.InteropServices.CollectionsMarshal.AsSpan(knots), k, maxima);
            var safe = true;
            for (var i = 0; i < maxima.Length; i++)
                if (knots[k + i] != knots[k + i + 1] && accumulated[k + i] + maxima[i] * error > tolerance)
                    safe = false;
            var trial = ReadTrial(best);
            if (!safe || rational && (trial.Left.Any(BadWeight) || trial.Right.Any(BadWeight)))
            {
                values[best] = noRemoval;
                continue;
            }
            for (var i = 0; i < maxima.Length; i++)
                if (knots[k + i] != knots[k + i + 1])
                    accumulated[k + i] += maxima[i] * error;

            points[best - 3] = trial.Left;
            points[best - 1] = trial.Right;
            points.RemoveAt(best - 2);
            accumulated[best - 1] = Math.Max(accumulated[best - 1], accumulated[best]);
            accumulated.RemoveAt(best);
            knots.RemoveAt(best);
            values.RemoveAt(best);
            for (var i = Math.Max(best - 3, degree + 1); i <= Math.Min(points.Count - 1, best + 2); i++)
                if (knots[i] != knots[i + 1] && values[i] != noRemoval)
                    values[i] = values[i] == double.MaxValue ? ReadTrial(i).Error : Math.Max(values[i], ReadTrial(i).Error);
        }

        if (points.Count == ControlPointCountU)
            return this;
        var net = new Point3d[points.Count * _countV];
        var weights = rational ? new double[net.Length] : [];
        for (var i = 0; i < points.Count; i++)
            for (var v = 0; v < _countV; v++)
            {
                var p = points[i][v];
                var index = i * _countV + v;
                if (rational)
                {
                    if (!p.TryGetCartesianPoint(out net[index]))
                        throw new ArithmeticException("The native skin knot recovery produced a nonfinite point.");
                    weights[index] = p.Weight;
                }
                else
                    net[index] = p.Numerator.AsPoint();
            }
        return new(DegreeU, DegreeV, net, System.Runtime.InteropServices.CollectionsMarshal.AsSpan(knots), _knotsV, weights);

        static bool BadWeight(HomogeneousPoint3d h) => h.Weight is < 1e-3 or > 100;

        (HomogeneousPoint3d[] Left, HomogeneousPoint3d[] Right, double Error) ReadTrial(int r)
        {
            var u = knots[r];
            var i = r - degree;
            var j = r - 1;
            var a = (knots[i + degree + 1] - knots[i]) / (u - knots[i]);
            var b = (knots[j + degree + 1] - knots[j]) / (knots[j + degree + 1] - u);
            var d = (u - knots[i + 1]) / (knots[i + degree + 2] - knots[i + 1]);
            var left = new HomogeneousPoint3d[_countV];
            var right = new HomogeneousPoint3d[_countV];
            var worst = -1d;
            for (var v = 0; v < _countV; v++)
            {
                left[v] = Combine(a, points[i][v], points[i - 1][v]);
                right[v] = Combine(b, points[j][v], points[j + 1][v]);
                var expected = Combine(d, right[v], left[v]);
                var held = points[i + 1][v];
                var off = held.Numerator.Subtract(expected.Numerator);
                var w = held.Weight - expected.Weight;
                var error = Math.Sqrt(off.X * off.X + off.Y * off.Y + off.Z * off.Z + (rational ? w * w : 0));
                if (error > worst)
                    worst = error;
            }
            return (left, right, worst);
        }

        static HomogeneousPoint3d Combine(double a, HomogeneousPoint3d first, HomogeneousPoint3d second) =>
            new(first.Numerator.Scale(a).Add(second.Numerator.Scale(1 - a)), a * first.Weight + (1 - a) * second.Weight);
    }
}
