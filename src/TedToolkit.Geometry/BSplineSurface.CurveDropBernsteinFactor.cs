namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private sealed partial class CurveDropTrace
    {
        private static BoundaryNormalRoot? ReadBernsteinFactorRoot(double[][] primary, double[][] primaryWeight,
            double[][] secondary, double[][] secondaryWeight, bool useTransverse)
        {
            var firstScale = MaximumMagnitude(primary);
            var secondScale = MaximumMagnitude(secondary);
            var firstRoundoff = NormalSpanRoundoff * primaryWeight.Min(column => column.Min());
            var secondRoundoff = NormalSpanRoundoff * secondaryWeight.Min(column => column.Min());
            if (!(firstRoundoff > 0 && secondRoundoff > 0 &&
                firstScale > firstRoundoff && secondScale > secondRoundoff))
                return null;

            var f = ReduceEdgeDegree(UnitCoefficients(primary, firstScale), firstRoundoff / firstScale);
            var g = ReduceEdgeDegree(UnitCoefficients(secondary, secondScale), secondRoundoff / secondScale);
            var fAtStart = f.Select(column => new[] { column[0] }).ToArray();
            var gAtStart = g.Select(column => new[] { column[0] }).ToArray();
            var sourceDegree = f[0].Length - 1;
            for (var edgeDegree = Math.Min(f.Length, g.Length) - 1; edgeDegree > 0; edgeDegree--)
            {
                // A cofactor relation on the full rectangle must also hold at the source endpoint.
                if (!TryReadCofactors(fAtStart, gAtStart, edgeDegree, 0, out _, out _))
                    continue;
                for (var cofactorDegree = 0; cofactorDegree <= sourceDegree; cofactorDegree++)
                {
                    if (!TryReadCofactors(f, g, edgeDegree, cofactorDegree, out var a, out var b))
                        continue;
                    if (Verify(a, b, edgeDegree, sourceDegree - cofactorDegree) is { } root)
                        return root;
                }
            }
            return null;

            BoundaryNormalRoot? Verify(double[][] a, double[][] b, int edgeDegree, int factorSourceDegree)
            {
                var rows = ((long)primary.Length + secondary.Length) * primary[0].Length;
                var columns = (edgeDegree + 1L) * (factorSourceDegree + 1L);
                if (!FitsFactorSystem(rows, columns))
                    return null;
                var aInOriginalBasis = ElevateEdgeDegree(a, primary.Length - 1 - edgeDegree);
                var bInOriginalBasis = ElevateEdgeDegree(b, secondary.Length - 1 - edgeDegree);
                var firstSigned = StrictSign(aInOriginalBasis, NormalSpanRoundoff * MaximumMagnitude(aInOriginalBasis)) == 1;
                // The caller tries the swapped equations when only the second cofactor is signed.
                if (!firstSigned && StrictSign(bInOriginalBasis, NormalSpanRoundoff * MaximumMagnitude(bInOriginalBasis)) != 0)
                    return null;
                var combination = firstSigned ? null : ReadPositiveCofactorCombination(aInOriginalBasis, bInOriginalBasis);

                var firstProduct = ProductMatrix(aInOriginalBasis, edgeDegree, factorSourceDegree);
                var secondProduct = ProductMatrix(bInOriginalBasis, edgeDegree, factorSourceDegree);
                var coefficients = new DenseMatrix(firstProduct.RowCount + secondProduct.RowCount, firstProduct.ColumnCount);
                var values = new double[coefficients.RowCount];
                var allowances = new double[values.Length];
                WriteEquation(firstProduct, primary, primaryWeight, firstScale, 0);
                WriteEquation(secondProduct, secondary, secondaryWeight, secondScale, firstProduct.RowCount);
                if (!TrySolveFactorSystem(coefficients, values, out var rootValues, out var residual))
                    return null;
                var firstMargin = 0d;
                var secondMargin = 0d;
                for (var i = 0; i < residual.Length; i++)
                {
                    if (!(allowances[i] > 0 && Math.Abs(residual[i]) <= allowances[i]))
                        return null;
                    if (i < firstProduct.RowCount)
                        firstMargin = Math.Max(firstMargin, allowances[i]);
                    else
                        secondMargin = Math.Max(secondMargin, allowances[i]);
                }

                var root = ReadCoefficientNet(rootValues, 0, edgeDegree, factorSourceDegree);
                var orientation = ReadFactorOrientation(root, out var minimumSlope);
                if (orientation == 0)
                    return null;
                if (combination is { } mix)
                {
                    var equation = CombineEdgeNets(primary, secondary,
                        mix.First.Select(value => value / firstScale).ToArray(),
                        mix.Second.Select(value => value / secondScale).ToArray());
                    var firstWeight = mix.First.Max(value => Math.Abs(value));
                    var secondWeight = mix.Second.Max(value => Math.Abs(value));
                    var arithmeticMargin = NormalSpanRoundoff * (firstWeight + secondWeight + MaximumMagnitude(root) *
                        (firstWeight * MaximumMagnitude(aInOriginalBasis) + secondWeight * MaximumMagnitude(bInOriginalBasis)));
                    var reconstructionMargin = firstWeight * firstMargin + secondWeight * secondMargin + arithmeticMargin;
                    var bracketMargin = firstWeight * (firstRoundoff / firstScale) +
                        secondWeight * (secondRoundoff / secondScale) + arithmeticMargin;
                    if (Brackets(equation, orientation, bracketMargin) &&
                        minimumSlope > QuotientSlopeError(mix.Cofactor, equation.Length - 1, reconstructionMargin, 1))
                    {
                        var direction = ReadAlongRootOrientation(equation, useTransverse ? secondary : primary, orientation);
                        if (direction != 0)
                            return new(orientation, direction, CombinedEquation: equation);
                    }
                }
                if (!firstSigned)
                    return ReadLocalCofactorRoot(UnitCoefficients(primary, firstScale), UnitCoefficients(secondary, secondScale),
                        aInOriginalBasis, bInOriginalBasis, root, orientation, minimumSlope, firstMargin, secondMargin, useTransverse);
                if (!Brackets(primary, orientation, firstRoundoff) ||
                    !(minimumSlope > QuotientSlopeError(aInOriginalBasis, primary.Length - 1, firstMargin, 1)))
                    return null;
                var alongDirection = useTransverse ? ReadAlongRootOrientation(primary, secondary, orientation) : orientation;
                return alongDirection != 0 ? new(orientation, alongDirection, useTransverse) : null;

                void WriteEquation(DenseMatrix product, double[][] original, double[][] weights, double scale, int offset)
                {
                    var count = original[0].Length;
                    for (var i = 0; i < product.RowCount; i++)
                    {
                        product.GetRowSpan(i).CopyTo(coefficients.GetRowSpan(offset + i));
                        values[offset + i] = original[i / count][i % count] / scale;
                        allowances[offset + i] = NormalSpanRoundoff * weights[i / count][i % count] / scale;
                    }
                }
            }
        }

        private static bool TryReadCofactors(double[][] f, double[][] g, int factorEdgeDegree, int cofactorSourceDegree,
            out double[][] a, out double[][] b)
        {
            // Solve F B - G A = 0 directly in the tensor Bernstein basis.
            // Fixing the first coefficient of A removes common scaling freedom.
            var aDegree = f.Length - 1 - factorEdgeDegree;
            var bDegree = g.Length - 1 - factorEdgeDegree;
            a = [];
            b = [];
            var rows = ((long)f.Length + bDegree) * ((long)f[0].Length + cofactorSourceDegree);
            var columns = ((long)aDegree + bDegree + 2) * (cofactorSourceDegree + 1L) - 1;
            if (!FitsFactorSystem(rows, columns))
                return false;
            var gTimesA = ProductMatrix(g, aDegree, cofactorSourceDegree);
            var fTimesB = ProductMatrix(f, bDegree, cofactorSourceDegree);
            var aColumns = gTimesA.ColumnCount;
            var coefficients = new DenseMatrix(gTimesA.RowCount, aColumns + fTimesB.ColumnCount - 1);
            var values = new double[coefficients.RowCount];
            for (var row = 0; row < coefficients.RowCount; row++)
            {
                values[row] = gTimesA[row, 0];
                for (var i = 1; i < aColumns; i++)
                    coefficients[row, i - 1] = -gTimesA[row, i];
                fTimesB.GetRowSpan(row).CopyTo(coefficients.GetRowSpan(row)[(aColumns - 1)..]);
            }
            if (!TrySolveFactorSystem(coefficients, values, out var solution, out var residual))
                return false;
            var margin = NormalSpanRoundoff * Math.Max(1, solution.Max(value => Math.Abs(value)));
            if (residual.Any(error => !(Math.Abs(error) <= margin)))
                return false;

            double[] cofactors = [1, .. solution];
            a = ReadCoefficientNet(cofactors, 0, aDegree, cofactorSourceDegree);
            b = ReadCoefficientNet(cofactors, aColumns, bDegree, cofactorSourceDegree);
            return true;
        }

        private static bool FitsFactorSystem(long rows, long columns) =>
            columns > 0 && rows >= columns && rows <= Array.MaxLength / columns;

        private static DenseMatrix ProductMatrix(double[][] known, int edgeDegree, int sourceDegree)
        {
            var knownEdge = known.Length - 1;
            var knownSource = known[0].Length - 1;
            var outputSourceCount = knownSource + sourceDegree + 1;
            var inputSourceCount = sourceDegree + 1;
            var matrix = new DenseMatrix(checked((knownEdge + edgeDegree + 1) * outputSourceCount),
                checked((edgeDegree + 1) * inputSourceCount));
            var edgeBlend = new double[Math.Min(knownEdge, edgeDegree) + 1];
            var sourceBlend = new double[Math.Min(knownSource, sourceDegree) + 1];
            for (var edge = 0; edge <= knownEdge + edgeDegree; edge++)
            {
                var firstEdge = SplineControlNet.FillProductWeights(knownEdge, edgeDegree, edge, edgeBlend, out var edgeCount);
                for (var source = 0; source < outputSourceCount; source++)
                {
                    var firstSource = SplineControlNet.FillProductWeights(knownSource, sourceDegree, source,
                        sourceBlend, out var sourceCount);
                    var row = matrix.GetRowSpan(edge * outputSourceCount + source);
                    for (var i = 0; i < edgeCount; i++)
                    for (var j = 0; j < sourceCount; j++)
                    {
                        var knownS = firstEdge + i;
                        var knownT = firstSource + j;
                        var unknownIndex = (edge - knownS) * inputSourceCount + source - knownT;
                        row[unknownIndex] = edgeBlend[i] * sourceBlend[j] * known[knownS][knownT];
                    }
                }
            }
            return matrix;
        }

        private static bool TrySolveFactorSystem(DenseMatrix matrix, double[] values, out double[] solution, out double[] residual)
        {
            solution = new double[matrix.ColumnCount];
            residual = new double[values.Length];
            const double singularValueTolerance = 8 * DropRoundoff;
            if (!matrix.TryFactorSvd(out var factorization) ||
                !factorization.TrySolve(values, solution, singularValueTolerance))
                return false;

            ReadError(solution, residual);
            var correction = new double[solution.Length];
            if (factorization.TrySolve(residual, correction, singularValueTolerance))
            {
                for (var i = 0; i < solution.Length; i++)
                    solution[i] += correction[i];
                ReadError(solution, residual);
            }
            return true;

            void ReadError(double[] candidate, double[] error)
            {
                for (var i = 0; i < values.Length; i++)
                {
                    var sum = values[i];
                    var row = matrix.GetRowSpan(i);
                    for (var j = 0; j < candidate.Length; j++)
                        sum = Math.FusedMultiplyAdd(-row[j], candidate[j], sum);
                    error[i] = sum;
                }
            }
        }

        private static double[][] ReadCoefficientNet(double[] values, int offset, int edgeDegree, int sourceDegree)
        {
            var count = sourceDegree + 1;
            var net = new double[edgeDegree + 1][];
            for (var j = 0; j < net.Length; j++)
                net[j] = values.AsSpan(offset + j * count, count).ToArray();
            return net;
        }

        private static double[][] UnitCoefficients(double[][] net, double scale) =>
            net.Select(column => column.Select(value => value / scale).ToArray()).ToArray();

        private static double[][] ElevateEdgeDegree(double[][] net, int degree)
        {
            var from = net.Length - 1;
            if (degree == from)
                return net;
            var elevated = new double[degree + 1][];
            var blend = new double[Math.Min(from, degree - from) + 1];
            for (var j = 0; j <= degree; j++)
            {
                var start = SplineControlNet.FillProductWeights(from, degree - from, j, blend, out var count);
                var column = new double[net[0].Length];
                for (var k = 0; k < count; k++)
                    for (var i = 0; i < column.Length; i++)
                        column[i] = Math.FusedMultiplyAdd(blend[k], net[start + k][i], column[i]);
                elevated[j] = column;
            }
            return elevated;
        }

        private static double[][] ReduceEdgeDegree(double[][] net, double allowance)
        {
            while (net.Length > 2)
            {
                var degree = net.Length - 1;
                var reduced = new double[degree][];
                reduced[0] = net[0];
                reduced[^1] = net[^1];
                var middle = (degree - 1) / 2;
                for (var j = 1; j <= middle; j++)
                    reduced[j] = RemoveElevation(net[j], reduced[j - 1], (double)j / degree);
                for (var j = degree - 2; j > middle; j--)
                    reduced[j] = RemoveElevation(net[j + 1], reduced[j + 1], (double)(degree - 1 - j) / degree);
                var elevated = ElevateEdgeDegree(reduced, degree);
                for (var j = 1; j < degree; j++)
                    for (var i = 0; i < net[j].Length; i++)
                        if (!(Math.Abs(elevated[j][i] - net[j][i]) <= allowance))
                            return net;
                net = reduced;
            }
            return net;

            static double[] RemoveElevation(double[] original, double[] adjacent, double fraction)
            {
                var reduced = new double[original.Length];
                for (var i = 0; i < reduced.Length; i++)
                    reduced[i] = Math.FusedMultiplyAdd(-fraction, adjacent[i], original[i]) / (1 - fraction);
                return reduced;
            }
        }
    }
}
