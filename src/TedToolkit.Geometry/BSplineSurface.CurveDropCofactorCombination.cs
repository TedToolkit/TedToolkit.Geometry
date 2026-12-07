namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private sealed partial class CurveDropTrace
    {
        private static (double[] First, double[] Second, double[][] Cofactor)? ReadPositiveCofactorCombination(
            double[][] first, double[][] second)
        {
            var degree = Math.Max(first.Length, second.Length) - 1;
            var a = ElevateEdgeDegree(first, degree);
            var b = ElevateEdgeDegree(second, degree);
            var scaleA = MaximumMagnitude(a);
            var scaleB = MaximumMagnitude(b);
            if (!(scaleA > 0 && double.IsFinite(scaleA) && scaleB > 0 && double.IsFinite(scaleB)))
                return null;
            var unitA = UnitCoefficients(a, scaleA);
            var unitB = UnitCoefficients(b, scaleB);

            // After scaling the larger combination weight to unit magnitude,
            // each coefficient gives a linear bound on the remaining weight.
            foreach (var sign in new[] { 1d, -1d })
            {
                if (FindOtherWeight(unitA, unitB, sign) is { } secondWeight &&
                    Verify([sign / scaleA], [secondWeight / scaleB]) is { } firstFixed)
                    return firstFixed;
                if (FindOtherWeight(unitB, unitA, sign) is { } firstWeight &&
                    Verify([firstWeight / scaleA], [sign / scaleB]) is { } secondFixed)
                    return secondFixed;
            }
            foreach (var sign in new[] { 1d, -1d })
            {
                if (FitAffineCofactorMultiplier(unitA, unitB, sign) is { } aWeight &&
                    Verify([aWeight.Start / scaleA, aWeight.End / scaleA], [sign / scaleB]) is { } aAffine)
                    return aAffine;
                if (FitAffineCofactorMultiplier(unitB, unitA, sign) is { } bWeight &&
                    Verify([sign / scaleA], [bWeight.Start / scaleB, bWeight.End / scaleB]) is { } bAffine)
                    return bAffine;
            }
            return null;

            (double[] First, double[] Second, double[][] Cofactor)? Verify(double[] weightA, double[] weightB)
            {
                if (!weightA.All(double.IsFinite) || !weightB.All(double.IsFinite))
                    return null;
                var cofactor = CombineEdgeNets(a, b, weightA, weightB);
                return StrictSign(cofactor, NormalSpanRoundoff * MaximumMagnitude(cofactor)) == 1
                    ? (weightA, weightB, cofactor)
                    : null;
            }

            static double? FindOtherWeight(double[][] fixedNet, double[][] variableNet, double sign)
            {
                var lower = -1d;
                var upper = 1d;
                for (var j = 0; j < fixedNet.Length; j++)
                {
                    for (var i = 0; i < fixedNet[j].Length; i++)
                    {
                        var allowance = NormalSpanRoundoff - sign * fixedNet[j][i];
                        var slope = variableNet[j][i];
                        if (slope > 0)
                            lower = Math.Max(lower, allowance / slope);
                        else if (slope < 0)
                            upper = Math.Min(upper, allowance / slope);
                        else if (allowance >= 0)
                            return null;
                        if (lower > upper)
                            return null;
                    }
                }
                return double.Lerp(lower, upper, .5);
            }
        }

        private static (double Start, double End)? FitAffineCofactorMultiplier(double[][] variableNet, double[][] fixedNet,
            double sign)
        {
            // Multiplication by an affine Bernstein polynomial gives two
            // unknowns. Each coefficient of the sum bounds those variables.
            var products = ProductMatrix(variableNet, edgeDegree: 1, sourceDegree: 0);
            var elevated = ElevateEdgeDegree(fixedNet, variableNet.Length);
            var sourceCount = fixedNet[0].Length;
            var lower = double.NegativeInfinity;
            var upper = double.PositiveInfinity;
            var secondLower = new List<(double First, double Second, double Minimum)>();
            var secondUpper = new List<(double First, double Second, double Minimum)>();
            for (var row = 0; row < products.RowCount; row++)
            {
                var first = products[row, 0];
                var second = products[row, 1];
                var minimum = NormalSpanRoundoff - sign * elevated[row / sourceCount][row % sourceCount];
                if (second > 0)
                    secondLower.Add((first, second, minimum));
                else if (second < 0)
                    secondUpper.Add((first, second, minimum));
                else if (!Constrain(first, minimum, ref lower, ref upper))
                    return null;
            }

            // Pair a lower and an upper bound to eliminate the second
            // variable without dividing by small coefficients.
            foreach (var bottom in secondLower)
            foreach (var top in secondUpper)
            {
                var first = Math.FusedMultiplyAdd(-top.Second, bottom.First, bottom.Second * top.First);
                var minimum = Math.FusedMultiplyAdd(-top.Second, bottom.Minimum, bottom.Second * top.Minimum);
                if (!Constrain(first, minimum, ref lower, ref upper))
                    return null;
            }
            var start = Interior(lower, upper);
            if (!double.IsFinite(start))
                return null;
            lower = double.NegativeInfinity;
            upper = double.PositiveInfinity;
            foreach (var row in secondLower)
                if (!Constrain(row.Second, Math.FusedMultiplyAdd(-row.First, start, row.Minimum), ref lower, ref upper))
                    return null;
            foreach (var row in secondUpper)
                if (!Constrain(row.Second, Math.FusedMultiplyAdd(-row.First, start, row.Minimum), ref lower, ref upper))
                    return null;
            var end = Interior(lower, upper);
            return double.IsFinite(end) ? (start, end) : null;

            static bool Constrain(double coefficient, double minimum, ref double lower, ref double upper)
            {
                if (coefficient > 0)
                    lower = Math.Max(lower, minimum / coefficient);
                else if (coefficient < 0)
                    upper = Math.Min(upper, minimum / coefficient);
                else if (minimum > 0)
                    return false;
                return lower <= upper && lower < double.PositiveInfinity && upper > double.NegativeInfinity;
            }

            static double Interior(double lower, double upper)
            {
                if (lower < 0 && upper > 0)
                    return 0;
                if (double.IsNegativeInfinity(lower))
                    return upper - Math.Max(1, Math.Abs(upper) / 2);
                if (double.IsPositiveInfinity(upper))
                    return lower + Math.Max(1, Math.Abs(lower) / 2);
                return double.Lerp(lower, upper, .5);
            }
        }

        private static double[][] CombineEdgeNets(double[][] first, double[][] second, double[] firstWeight, double[] secondWeight)
        {
            var a = firstWeight.Length == 1 ? first : MultiplyByEdgePolynomial(first, firstWeight);
            var b = secondWeight.Length == 1 ? second : MultiplyByEdgePolynomial(second, secondWeight);
            var scaleA = firstWeight.Length == 1 ? firstWeight[0] : 1;
            var scaleB = secondWeight.Length == 1 ? secondWeight[0] : 1;
            var degree = Math.Max(a.Length, b.Length) - 1;
            a = ElevateEdgeDegree(a, degree);
            b = ElevateEdgeDegree(b, degree);
            var combined = new double[degree + 1][];
            for (var j = 0; j < combined.Length; j++)
            {
                var column = new double[a[j].Length];
                for (var i = 0; i < column.Length; i++)
                    column[i] = Math.FusedMultiplyAdd(scaleA, a[j][i], scaleB * b[j][i]);
                combined[j] = column;
            }
            return combined;
        }

        private static double[][] MultiplyByEdgePolynomial(double[][] net, double[] multiplier)
        {
            var product = ProductMatrix(net, multiplier.Length - 1, sourceDegree: 0);
            var coefficients = new double[product.RowCount];
            for (var row = 0; row < product.RowCount; row++)
                for (var column = 0; column < multiplier.Length; column++)
                    coefficients[row] = Math.FusedMultiplyAdd(product[row, column], multiplier[column], coefficients[row]);
            return ReadCoefficientNet(coefficients, 0, net.Length + multiplier.Length - 2, net[0].Length - 1);
        }
    }
}
