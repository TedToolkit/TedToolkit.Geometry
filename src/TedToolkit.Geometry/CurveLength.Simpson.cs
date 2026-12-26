// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the certified arc-length bracket in curve/length_bound/simpson.rs::length.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public static partial class CurveLength
{
    // curve/length_bound.rs::Span::of. Take local homogeneous differences before
    // subdividing. The span's point and weight errors belong to every descendant:
    // nonnegative de Casteljau coefficients sum to one, so halving cannot reduce
    // the inherited uncertainty. Keep the already rounded extraction enclosure.
    private static bool PrepareLengthSpan(Span<RoundedSplineControl> controls)
    {
        var origin = controls[0].Project();
        if (!origin.IsFinite)
            return false;

        var size = 0d;
        var weight = 0d;
        foreach (ref var pole in controls)
        {
            var w = pole.Weight;
            var delta = new RoundedVector3d(
                pole.X.TightSubtract(w.TightMultiply(origin.X.Low)),
                pole.Y.TightSubtract(w.TightMultiply(origin.Y.Low)),
                pole.Z.TightSubtract(w.TightMultiply(origin.Z.Low)));
            pole = new(delta.X, delta.Y, delta.Z, w);
            size = Math.Max(size, delta.Length().High);
            weight = Math.Max(weight, w.High);
        }

        // Nine rounding steps per blossom level, plus three in the difference form.
        var steps = 9 * (controls.Length - 1);
        var positionError = Gamma(steps + 3) * size;
        var weightError = Gamma(steps) * weight;
        if (!double.IsFinite(positionError) || !double.IsFinite(weightError))
            return false;
        foreach (ref var pole in controls)
        {
            pole = new(Enclose(pole.X, positionError), Enclose(pole.Y, positionError),
                Enclose(pole.Z, positionError), Enclose(pole.Weight, weightError));
            if (!(pole.Weight.Low > 0))
                return false;
        }
        return true;

        static double Gamma(int count)
        {
            var error = count * Math.ScaleB(1, -53);
            return error / (1 - error);
        }

        static Interval Enclose(Interval coordinate, double radius)
        {
            var center = coordinate.Low * .5 + coordinate.High * .5;
            return coordinate.Hull(Interval.Outward(center - radius, center + radius));
        }
    }

    // N = A'W - AW' for a homogeneous piece (A, W). The speed is sqrt(N·N) / W².
    // A Taylor coefficient of order k is the kth derivative divided by k!.
    private static (RoundedInterval Length, double RemainderWidth)? ReadSimpsonBracket(ReadOnlySpan<RoundedSplineControl> controls)
    {
        const int maximumDegree = 16;
        const int terms = 5;
        var degree = controls.Length - 1;
        if (degree is < 1 or > maximumDegree)
            return null;
        Span<Interval> weights = stackalloc Interval[maximumDegree + 1];
        for (var i = 0; i <= degree; i++)
            weights[i] = controls[i].Weight;
        var w = weights[..controls.Length];
        Span<Interval> factors = stackalloc Interval[terms];
        Span<Interval> weightWork = stackalloc Interval[maximumDegree + 1];
        w.CopyTo(weightWork);
        var weightNodes = ReadSpeedPolynomial(weightWork[..controls.Length], factors);
        if (!(factors[0].Low > 0) || !factors[0].IsFinite)
            return null;

        Span<Interval> squared = stackalloc Interval[terms];
        squared.Clear();
        var squares = default(RoundedVector3d);
        var m = 2 * degree - 2;
        Span<Interval> numerator = stackalloc Interval[2 * maximumDegree - 1];
        Span<Interval> coefficients = stackalloc Interval[terms];
        for (var axis = 0; axis < 3; axis++)
        {
            // Pair terms i,j in the Bernstein product with j,i before summing.
            // Their antisymmetry factors the common parameter endpoints out of N.
            for (var k = 0; k <= m; k++)
            {
                var norm = Binomial(m, k);
                Interval sum = 0;
                for (var i = (k + 1) / 2 + 1; i <= Math.Min(degree, k + 1); i++)
                {
                    var j = k + 1 - i;
                    var pair = Component(controls[i], axis) * w[j] - Component(controls[j], axis) * w[i];
                    var factor = (i - j) * Binomial(degree, i) * Binomial(degree, j);
                    var quotient = factor / norm;
                    sum += double.IsInteger(quotient) ? ScaleLengthTerm(pair, quotient) : pair * factor / norm;
                }
                numerator[k] = sum;
            }

            var nodes = ReadSpeedPolynomial(numerator[..(m + 1)], coefficients);
            squares += new RoundedVector3d(nodes.X.Square(), nodes.Y.Square(), nodes.Z.Square());
            for (var k = 0; k < terms; k++)
                for (var i = k / 2; i >= 0; i--)
                    squared[k] += ProductTerm(coefficients, i, k - i);
        }
        if (!(squared[0].Low > 0) || !squared[0].IsFinite)
            return null;

        // Solve S² = N·N by increasing order, then divide the series twice by W.
        var speed = coefficients;
        speed[0] = Root(squared[0]);
        var inverse = (Interval)0.5 / speed[0];
        for (var k = 1; k < terms; k++)
        {
            var rest = squared[k];
            for (var i = 1; i <= k / 2; i++)
                rest -= ProductTerm(speed, i, k - i);
            speed[k] = rest * inverse;
        }
        for (var pass = 0; pass < 2; pass++)
            for (var k = 0; k < terms; k++)
            {
                var numeratorTerm = speed[k];
                for (var i = 1; i <= k; i++)
                    numeratorTerm -= factors[i] * speed[k - i];
                speed[k] = numeratorTerm / factors[0];
            }

        // Simpson on [0,1] subtracts speed''''(xi)/2880 = Taylor[4]/120.
        var start = Root(squares.X) / weightNodes.X.Square();
        var middle = Root(squares.Y) / weightNodes.Y.Square();
        var end = Root(squares.Z) / weightNodes.Z.Square();
        var remainder = speed[4] / 120;
        var length = (start + middle * 4 + end) / 6 - remainder;
        return length.IsFinite ? (length, remainder.High - remainder.Low) : null;

        static Interval Component(RoundedSplineControl pole, int index) =>
            index == 0 ? pole.X : index == 1 ? pole.Y : pole.Z;

        static Interval Root(Interval value) =>
            Interval.Outward(Math.Sqrt(Math.Max(0, value.Low)), Math.Sqrt(value.High));

        static Interval ProductTerm(ReadOnlySpan<Interval> s, int i, int j) =>
            i == j ? s[i].Square() : s[i] * s[j] * 2;
    }

    // Return the values at 0, 1/2 and 1. Then replace the working array by
    // successive forward differences to enclose the Taylor coefficients over the piece.
    private static RoundedVector3d ReadSpeedPolynomial(Span<Interval> poles, Span<Interval> coefficients)
    {
        var degree = poles.Length - 1;
        Interval sum = 0;
        for (var i = 0; i <= degree; i++)
            sum += ScaleLengthTerm(poles[i], Binomial(degree, i));
        var nodes = new RoundedVector3d(poles[0], ScaleLengthTerm(sum, Math.ScaleB(1, -degree)), poles[^1]);
        coefficients.Clear();
        for (var k = 0; k < coefficients.Length && k <= degree; k++)
        {
            var range = poles[0];
            for (var i = 1; i <= degree - k; i++)
                range = range.Hull(poles[i]);
            coefficients[k] = ScaleLengthTerm(range, Binomial(degree, k));
            for (var i = 0; i < degree - k; i++)
                poles[i] = poles[i + 1] - poles[i];
        }
        return nodes;
    }

    private static RoundedInterval ScaleLengthTerm(Interval value, double factor) =>
        factor == 1 ? value : value * factor;

    private static double Binomial(int n, int k)
    {
        var value = 1d;
        for (var i = 0; i < Math.Min(k, n - k); i++)
            value = value * (n - i) / (i + 1);
        return value;
    }
}
