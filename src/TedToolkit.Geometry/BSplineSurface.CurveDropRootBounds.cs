namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private sealed partial class CurveDropTrace
    {
        private static int ReadAlongRootOrientation(double[][] transverse, double[][] along, int transverseDirection)
        {
            // The transverse equation already has a unique root for each
            // source parameter. Classify the along-edge derivative only near
            // that root, where it determines whether continuation is usable.
            var degree = along.Length - 1;
            var derivative = new double[degree][];
            for (var j = 0; j < degree; j++)
            {
                derivative[j] = new double[along[j].Length];
                for (var i = 0; i < derivative[j].Length; i++)
                    derivative[j][i] = degree * (along[j + 1][i] - along[j][i]);
            }
            var transverseMargin = NormalSpanRoundoff * MaximumMagnitude(transverse);
            var derivativeMargin = 2 * degree * NormalSpanRoundoff * MaximumMagnitude(along);
            var atStart = RootSlopeSign(transverse.Select(column => new[] { column[0] }).ToArray(),
                derivative.Select(column => new[] { column[0] }).ToArray());
            var atEnd = RootSlopeSign(transverse.Select(column => new[] { column[^1] }).ToArray(),
                derivative.Select(column => new[] { column[^1] }).ToArray());
            if (atStart == 0 || atEnd != atStart)
                return 0;
            return ProveSign(transverse, derivative, 0, 1) ? -atStart : 0;

            bool ProveSign(double[][] equation, double[][] slope, double start, double end)
            {
                var sign = RootSlopeSign(equation, slope);
                if (sign != 0)
                    return sign == atStart;
                if (end - start <= 2 * DropRoundoff)
                    return false;
                var middle = double.Lerp(start, end, .5);
                var (leftEquation, rightEquation) = SplitBernsteinSource(equation, .5);
                var (leftSlope, rightSlope) = SplitBernsteinSource(slope, .5);
                return ProveSign(leftEquation, leftSlope, start, middle) &&
                    ProveSign(rightEquation, rightSlope, middle, end);
            }

            int RootSlopeSign(double[][] equation, double[][] slope)
            {
                var (low, high) = ReadBernsteinRootStrip(equation, transverseDirection, transverseMargin);
                if (low > high)
                    return 0;
                return StrictSign(RestrictBernsteinEdge(slope, low, high), derivativeMargin);
            }
        }

        private static (double Lower, double Upper) ReadBernsteinRootStrip(double[][] equation, int direction, double margin)
        {
            var scratch = new double[equation.Length];
            return (BoundaryOfRoots(lower: true), BoundaryOfRoots(lower: false));

            double BoundaryOfRoots(bool lower)
            {
                var low = 0d;
                var high = 1d;
                var polarity = lower ? direction : -direction;
                for (var pass = 0; pass < 54; pass++)
                {
                    var middle = double.Lerp(low, high, .5);
                    if (middle == low || middle == high)
                        break;
                    // The evaluations below are Bernstein coefficients in
                    // the source parameter, so their signs bound the full cell.
                    var onOneSide = true;
                    for (var i = 0; i < equation[0].Length; i++)
                    {
                        for (var j = 0; j < equation.Length; j++)
                            scratch[j] = equation[j][i];
                        var value = BSplineCurve.EvaluateBernstein(scratch, middle, scratch);
                        if (!(polarity * value > margin))
                        {
                            onOneSide = false;
                            break;
                        }
                    }
                    if (onOneSide == lower)
                        low = middle;
                    else
                        high = middle;
                }
                return lower ? low : high;
            }
        }

        private static double[][] RestrictBernsteinEdge(double[][] net, double low, double high)
        {
            if (low == 0 && high == 1)
                return net;
            var columns = TransposeBernsteinNet(net);
            if (high < 1)
                (columns, _) = SplitBernsteinSource(columns, high);
            if (low > 0)
                (_, columns) = SplitBernsteinSource(columns, low / high);
            return TransposeBernsteinNet(columns);
        }

        private static (double[][] Left, double[][] Right) SplitBernsteinEdge(double[][] net)
        {
            var (left, right) = SplitBernsteinSource(TransposeBernsteinNet(net), .5);
            return (TransposeBernsteinNet(left), TransposeBernsteinNet(right));
        }

        private static double[][] TransposeBernsteinNet(double[][] columns)
        {
            var rows = new double[columns[0].Length][];
            for (var i = 0; i < rows.Length; i++)
            {
                rows[i] = new double[columns.Length];
                for (var j = 0; j < columns.Length; j++)
                    rows[i][j] = columns[j][i];
            }
            return rows;
        }

        private static (double[][] Left, double[][] Right) SplitBernsteinSource(double[][] columns, double fraction)
        {
            var left = new double[columns.Length][];
            var right = new double[columns.Length][];
            for (var i = 0; i < columns.Length; i++)
            {
                var work = (double[])columns[i].Clone();
                var n = work.Length - 1;
                left[i] = new double[work.Length];
                right[i] = new double[work.Length];
                left[i][0] = work[0];
                right[i][n] = work[n];
                for (var j = 1; j <= n; j++)
                {
                    for (var k = 0; k <= n - j; k++)
                        work[k] = double.Lerp(work[k], work[k + 1], fraction);
                    left[i][j] = work[0];
                    right[i][n - j] = work[n - j];
                }
            }
            return (left, right);
        }
    }
}
