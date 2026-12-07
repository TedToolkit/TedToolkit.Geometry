// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Verifies coupled boundary normal ranges for the SmSurfaceDropCurve path from USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private sealed partial class CurveDropTrace
    {
        private static BoundaryNormalRoot? ReadCoupledNormalRoot(DropControl[] source, DropControl[] edge,
            Vector3d[] tangent, Vector3d[] transverse)
        {
            // Each column is a polynomial in the source parameter in Bernstein
            // form. Only the edge coordinate changes basis for pseudo-division.
            var gap = new DropControl[edge.Length];
            var along = ReadEquation(tangent, out var alongWeight);
            var across = ReadEquation(transverse, out var acrossWeight);
            var direction = ReadCommonFactorOrientation(along, alongWeight, across, acrossWeight);
            if (direction != 0)
                return new(direction, direction);

            // Power conversion can lose accuracy at one endpoint of a narrow span.
            // Try the reflected edge coordinate with the same Bernstein verification.
            Array.Reverse(along);
            Array.Reverse(alongWeight);
            Array.Reverse(across);
            Array.Reverse(acrossWeight);
            direction = ReadCommonFactorOrientation(along, alongWeight, across, acrossWeight);
            if (direction != 0)
                return new(-direction, -direction);
            var root = ReadBernsteinFactorRoot(along, alongWeight, across, acrossWeight, useTransverse: false) ??
                ReadBernsteinFactorRoot(across, acrossWeight, along, alongWeight, useTransverse: true);
            if (root is not { } reflected)
            {
                Array.Reverse(along);
                Array.Reverse(alongWeight);
                Array.Reverse(across);
                Array.Reverse(acrossWeight);
                return ReadBernsteinFactorRoot(along, alongWeight, across, acrossWeight, useTransverse: false) ??
                    ReadBernsteinFactorRoot(across, acrossWeight, along, alongWeight, useTransverse: true);
            }
            if (reflected.CombinedEquation is { } equation)
                Array.Reverse(equation);
            if (reflected.Charts is { } charts)
            {
                for (var i = 0; i < charts.Length; i++)
                {
                    var chart = charts[i];
                    Array.Reverse(chart.Equation);
                    charts[i] = chart with { Edge = new(1 - chart.Edge.Max, 1 - chart.Edge.Min), Direction = -chart.Direction };
                }
            }
            return reflected with { EquationDirection = -reflected.EquationDirection, AlongDirection = -reflected.AlongDirection };

            double[][] ReadEquation(Vector3d[] directions, out double[][] weights)
            {
                var columns = new double[edge.Length + directions.Length - 1][];
                weights = new double[columns.Length][];
                for (var j = 0; j < columns.Length; j++)
                {
                    columns[j] = new double[source.Length];
                    weights[j] = new double[source.Length];
                }
                var blend = new double[Math.Min(gap.Length, directions.Length)];
                for (var i = 0; i < source.Length; i++)
                {
                    FillNormalGap(source[i], edge, gap);
                    for (var j = 0; j < columns.Length; j++)
                    {
                        var (value, weight) = DotCoefficient(gap, directions, j, blend);
                        columns[j][i] = value;
                        weights[j][i] = weight;
                    }
                }
                return columns;
            }
        }

        private static int ReadCommonFactorOrientation(double[][] along, double[][] alongWeight,
            double[][] across, double[][] acrossWeight)
        {
            var f = InEdgePowers(along);
            var g = InEdgePowers(across);
            var (dividend, divisor) = f.Length >= g.Length ? (f, g) : (g, f);
            if (divisor.Length < 3 ||
                StrictSign(divisor[^1], NormalSpanRoundoff * MaximumMagnitude(divisor)) == 0)
                return 0;

            var (_, remainder, _) = PseudoDivide(dividend, divisor);
            var factor = TrimEdgePowers(remainder,
                NormalSpanRoundoff * Math.Max(MaximumMagnitude(dividend), MaximumMagnitude(divisor)));
            if (factor.Length < 2)
                return 0;
            var magnitude = MaximumMagnitude(factor);
            var leadingSign = StrictSign(factor[^1], NormalSpanRoundoff * magnitude);
            if (leadingSign == 0)
                return 0;
            foreach (var column in factor)
                for (var i = 0; i < column.Length; i++)
                    column[i] = leadingSign * (column[i] / magnitude);

            var root = InEdgeBernstein(factor, factor.Length - 1);
            var orientation = ReadFactorOrientation(root, out var minimumSlope);
            if (orientation == 0 || !VerifyFactor(along, f, alongWeight, out var alongCofactor, out var alongAllowance))
                return 0;
            var sign = StrictSign(alongCofactor, NormalSpanRoundoff * MaximumMagnitude(alongCofactor));
            var direction = orientation * sign;
            var bracketAllowance = NormalSpanRoundoff * alongWeight.Min(column => column.Min());
            if (sign == 0 || !Brackets(along, direction, bracketAllowance) ||
                !(minimumSlope > QuotientSlopeError(alongCofactor, along.Length - 1, alongAllowance, sign)) ||
                !VerifyFactor(across, g, acrossWeight, out _, out _))
                return 0;
            // A nonvanishing along-edge cofactor gives the same bracket for
            // continuation by the original equation, and excludes extra branches.
            return direction;

            bool VerifyFactor(double[][] equation, double[][] powers, double[][] weights,
                out double[][] cofactor, out double allowance)
            {
                var (quotient, _, multiplier) = PseudoDivide(powers, factor);
                cofactor = InEdgeBernstein(quotient, equation.Length - root.Length);
                allowance = 0;
                if (!(multiplier.Min() > 0))
                    return false;

                // Verify multiplication in the original Bernstein basis,
                // including coefficients omitted by the power conversion.
                var blend = new double[Math.Min(root.Length, cofactor.Length)];
                for (var j = 0; j < equation.Length; j++)
                {
                    var expected = MultiplySource(equation[j], multiplier);
                    var scale = MultiplySource(weights[j], multiplier);
                    var reconstructed = new double[expected.Length];
                    var first = SplineControlNet.FillProductWeights(root.Length - 1, cofactor.Length - 1, j, blend, out var count);
                    for (var k = 0; k < count; k++)
                    {
                        var product = MultiplySource(root[first + k], cofactor[j - first - k]);
                        for (var i = 0; i < product.Length; i++)
                            reconstructed[i] = Math.FusedMultiplyAdd(blend[k], product[i], reconstructed[i]);
                    }
                    for (var i = 0; i < expected.Length; i++)
                    {
                        var errorLimit = NormalSpanRoundoff * scale[i];
                        if (!(errorLimit > 0 && Math.Abs(expected[i] - reconstructed[i]) <= errorLimit))
                            return false;
                        allowance = Math.Max(allowance, errorLimit);
                    }
                }
                return true;
            }
        }

        private static int ReadFactorOrientation(double[][] bernstein, out double minimumSlope)
        {
            var allowance = NormalSpanRoundoff * MaximumMagnitude(bernstein);
            var sign = bernstein[0][0] > bernstein[^1][0] ? 1 : -1;
            minimumSlope = double.PositiveInfinity;
            if (!Brackets(bernstein, sign, allowance))
                return 0;
            for (var i = 0; i < bernstein[0].Length; i++)
                for (var j = 1; j < bernstein.Length; j++)
                    minimumSlope = Math.Min(minimumSlope, sign * (bernstein[j - 1][i] - bernstein[j][i]));
            if (!(minimumSlope > allowance))
                return 0;
            minimumSlope *= bernstein.Length - 1;
            return sign;
        }

        private static bool Brackets(double[][] bernstein, int direction, double allowance) =>
            bernstein[0].All(value => direction * value >= -allowance) &&
            bernstein[^1].All(value => direction * value <= allowance);

        private static double QuotientSlopeError(double[][] cofactor, int degree, double allowance, int sign, double width = 1)
        {
            // For the reconstruction error e, Bernstein differences give
            // |e'| <= 2 degree |e|max. Bound the derivative of e/cofactor too.
            var lower = cofactor.Min(column => column.Min(value => sign * value));
            var difference = 0d;
            for (var j = 1; j < cofactor.Length; j++)
                for (var i = 0; i < cofactor[j].Length; i++)
                    difference = Math.Max(difference, Math.Abs(cofactor[j][i] - cofactor[j - 1][i]));
            var upperSlope = difference * (cofactor.Length - 1);
            return (allowance / lower) * (2 * degree * width + upperSlope / lower);
        }

        private static (double[][] Quotient, double[][] Remainder, double[] Multiplier) PseudoDivide(
            double[][] dividend, double[][] divisor)
        {
            // Multiply by the leading source polynomial at each cancellation
            // so the operation does not divide by a function of the source.
            var quotient = new double[dividend.Length - divisor.Length + 1][];
            var remainder = (double[][])dividend.Clone();
            var leading = divisor[^1];
            double[] multiplier = [1];
            for (var i = quotient.Length - 1; i >= 0; i--)
            {
                var last = i + divisor.Length - 1;
                var term = remainder[last];
                for (var j = 0; j < last; j++)
                    remainder[j] = MultiplySource(remainder[j], leading);
                for (var j = 0; j < divisor.Length - 1; j++)
                {
                    var subtract = MultiplySource(term, divisor[j]);
                    for (var k = 0; k < subtract.Length; k++)
                        remainder[i + j][k] -= subtract[k];
                }
                for (var j = i + 1; j < quotient.Length; j++)
                    quotient[j] = MultiplySource(quotient[j], leading);
                quotient[i] = term;
                multiplier = MultiplySource(multiplier, leading);
            }
            return (quotient, remainder[..(divisor.Length - 1)], multiplier);
        }

        private static double[] MultiplySource(double[] first, double[] second)
        {
            var product = new double[first.Length + second.Length - 1];
            var blend = new double[Math.Min(first.Length, second.Length)];
            for (var i = 0; i < product.Length; i++)
            {
                var start = SplineControlNet.FillProductWeights(first.Length - 1, second.Length - 1, i, blend, out var count);
                for (var k = 0; k < count; k++)
                    product[i] = Math.FusedMultiplyAdd(blend[k], first[start + k] * second[i - start - k], product[i]);
            }
            return product;
        }

        private static double[][] InEdgePowers(double[][] bernstein)
        {
            var degree = bernstein.Length - 1;
            var work = bernstein.Select(column => (double[])column.Clone()).ToArray();
            var powers = new double[bernstein.Length][];
            var binomial = 1d;
            for (var i = 0; i <= degree; i++)
            {
                powers[i] = work[0].Select(value => binomial * value).ToArray();
                for (var j = 0; j < degree - i; j++)
                    for (var k = 0; k < work[j].Length; k++)
                        work[j][k] = work[j + 1][k] - work[j][k];
                binomial *= (degree - i) / (i + 1d);
            }
            return TrimEdgePowers(powers, NormalSpanRoundoff * MaximumMagnitude(bernstein));
        }

        private static double[][] InEdgeBernstein(double[][] powers, int degree)
        {
            var bernstein = new double[degree + 1][];
            for (var i = 0; i <= degree; i++)
            {
                var column = new double[powers[0].Length];
                var ratio = 1d;
                for (var j = 0; j <= Math.Min(i, powers.Length - 1); j++)
                {
                    for (var k = 0; k < column.Length; k++)
                        column[k] = Math.FusedMultiplyAdd(ratio, powers[j][k], column[k]);
                    if (j < i)
                        ratio *= (i - j) / (double)(degree - j);
                }
                bernstein[i] = column;
            }
            return bernstein;
        }

        private static double[][] TrimEdgePowers(double[][] powers, double allowance)
        {
            var length = powers.Length;
            while (length > 1 && powers[length - 1].All(value => Math.Abs(value) <= allowance))
                length--;
            return powers[..length];
        }

        private static double MaximumMagnitude(double[][] net) => net.Max(column => column.Max(value => Math.Abs(value)));

        private static int StrictSign(double[] values, double allowance) =>
            values.All(value => value > allowance) ? 1 : values.All(value => value < -allowance) ? -1 : 0;

        private static int StrictSign(double[][] net, double allowance)
        {
            var sign = StrictSign(net[0], allowance);
            return sign != 0 && net.All(column => StrictSign(column, allowance) == sign) ? sign : 0;
        }
    }
}
