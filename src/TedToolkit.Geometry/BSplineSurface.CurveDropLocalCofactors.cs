namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private sealed partial class CurveDropTrace
    {
        private readonly record struct FactoredBoundaryEquation(double[][] Equation, double[][] Cofactor, double Error)
        {
            public (FactoredBoundaryEquation Left, FactoredBoundaryEquation Right) Split()
            {
                var (leftEquation, rightEquation) = SplitBernsteinSource(Equation, .5);
                var (leftCofactor, rightCofactor) = SplitBernsteinSource(Cofactor, .5);
                return (new(leftEquation, leftCofactor, Error), new(rightEquation, rightCofactor, Error));
            }
        }

        private static BoundaryNormalRoot? ReadLocalCofactorRoot(double[][] first, double[][] second,
            double[][] a, double[][] b, double[][] factor, int orientation, double minimumSlope,
            double firstAllowance, double secondAllowance, bool useTransverse)
        {
            var clearance = ReadJointCofactorClearance(a, b);
            if (!(clearance > 0))
                return null;

            var factorMagnitude = MaximumMagnitude(factor);
            var firstError = firstAllowance + NormalSpanRoundoff * (1 + factorMagnitude * MaximumMagnitude(a));
            var secondError = secondAllowance + NormalSpanRoundoff * (1 + factorMagnitude * MaximumMagnitude(b));
            // At a simultaneous root the more separated cofactor bounds |H|.
            // Leave a margin outside that strip for the local sign checks.
            var stripMargin = 2 * Math.Max(firstError, secondError) / clearance + NormalSpanRoundoff * factorMagnitude;
            if (!(stripMargin < minimumSlope))
                return null;

            var charts = new List<BoundaryRootChart>();
            var alongDirection = 0;
            return AddCharts(new(0, 1), new(first, a, firstError), new(second, b, secondError), factor)
                ? new(0, alongDirection, Charts: charts.ToArray())
                : null;

            bool AddCharts(ParameterInterval source, FactoredBoundaryEquation firstRow, FactoredBoundaryEquation secondRow,
                double[][] common)
            {
                var (low, high) = ReadBernsteinRootStrip(common, orientation, stripMargin);
                if (low < high)
                {
                    var along = useTransverse ? secondRow.Equation : firstRow.Equation;
                    var chart = TryReadChart(source, firstRow, along, low, high, !useTransverse) ??
                        TryReadChart(source, secondRow, along, low, high, useTransverse);
                    if (chart is { } candidate)
                    {
                        if (alongDirection != 0 && alongDirection != candidate.Along)
                            return false;
                        alongDirection = candidate.Along;
                        charts.Add(candidate.Chart);
                        return true;
                    }
                }

                if (source.Length <= 2 * DropRoundoff)
                    return false;
                var (leftFirst, rightFirst) = firstRow.Split();
                var (leftSecond, rightSecond) = secondRow.Split();
                var (leftFactor, rightFactor) = SplitBernsteinSource(common, .5);
                return AddCharts(new(source.Min, source.Midpoint), leftFirst, leftSecond, leftFactor) &&
                    AddCharts(new(source.Midpoint, source.Max), rightFirst, rightSecond, rightFactor);
            }

            (BoundaryRootChart Chart, int Along)? TryReadChart(ParameterInterval source, FactoredBoundaryEquation row,
                double[][] along, double low, double high, bool solvingAlong)
            {
                var cofactor = RestrictBernsteinEdge(row.Cofactor, low, high);
                var sign = StrictSign(cofactor, NormalSpanRoundoff * MaximumMagnitude(cofactor));
                var width = high - low;
                if (sign == 0 ||
                    !(minimumSlope * width > QuotientSlopeError(cofactor, row.Equation.Length - 1, row.Error, sign, width)))
                    return null;
                var equation = RestrictBernsteinEdge(row.Equation, low, high);
                var direction = orientation * sign;
                if (!Brackets(equation, direction, row.Error))
                    return null;
                var alongAtRoot = solvingAlong ? direction :
                    ReadAlongRootOrientation(equation, RestrictBernsteinEdge(along, low, high), direction);
                return alongAtRoot != 0 ? (new(source, new(low, high), equation, direction), alongAtRoot) : null;
            }
        }

        private static double ReadJointCofactorClearance(double[][] first, double[][] second)
        {
            var firstScale = MaximumMagnitude(first);
            var secondScale = MaximumMagnitude(second);
            if (!(firstScale > 0 && secondScale > 0))
                return 0;
            var firstMargin = NormalSpanRoundoff * firstScale;
            var secondMargin = NormalSpanRoundoff * secondScale;
            return BoundCell(first, second, 1, 1);

            double BoundCell(double[][] a, double[][] b, double edgeWidth, double sourceWidth)
            {
                var floor = Math.Max(LowerMagnitude(a) - firstMargin, LowerMagnitude(b) - secondMargin);
                if (floor > 0)
                    return floor;
                if (edgeWidth <= 2 * DropRoundoff && sourceWidth <= 2 * DropRoundoff)
                    return 0;
                if (NearSharedZeroAtCorner(a, b))
                    return 0;

                // Split the coordinate with more unresolved variation. The
                // smaller proven clearance covers both children.
                var edgeVariation = Math.Max(Variation(a, alongEdge: true) / firstScale,
                    Variation(b, alongEdge: true) / secondScale);
                var sourceVariation = Math.Max(Variation(a, alongEdge: false) / firstScale,
                    Variation(b, alongEdge: false) / secondScale);
                var splitEdge = sourceWidth <= 2 * DropRoundoff ||
                    edgeWidth > 2 * DropRoundoff && edgeVariation >= sourceVariation;
                var (leftA, rightA) = splitEdge ? SplitBernsteinEdge(a) : SplitBernsteinSource(a, .5);
                var (leftB, rightB) = splitEdge ? SplitBernsteinEdge(b) : SplitBernsteinSource(b, .5);
                if (splitEdge)
                    edgeWidth *= .5;
                else
                    sourceWidth *= .5;
                var left = BoundCell(leftA, leftB, edgeWidth, sourceWidth);
                return left > 0 ? Math.Min(left, BoundCell(rightA, rightB, edgeWidth, sourceWidth)) : 0;
            }

            bool NearSharedZeroAtCorner(double[][] a, double[][] b) =>
                NearZero(a[0][0], b[0][0]) || NearZero(a[0][^1], b[0][^1]) ||
                NearZero(a[^1][0], b[^1][0]) || NearZero(a[^1][^1], b[^1][^1]);

            bool NearZero(double a, double b) => Math.Abs(a) <= firstMargin && Math.Abs(b) <= secondMargin;

            static double LowerMagnitude(double[][] net) =>
                Math.Max(net.Min(column => column.Min()), -net.Max(column => column.Max()));

            static double Variation(double[][] net, bool alongEdge)
            {
                var difference = 0d;
                var start = alongEdge ? 1 : 0;
                for (var j = start; j < net.Length; j++)
                    for (var i = 1 - start; i < net[j].Length; i++)
                        difference = Math.Max(difference, Math.Abs(net[j][i] - net[j - start][i - (1 - start)]));
                return difference * (alongEdge ? net.Length - 1 : net[0].Length - 1);
            }
        }
    }
}
