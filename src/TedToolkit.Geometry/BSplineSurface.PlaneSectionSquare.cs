using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private sealed partial class PlaneSectionSearch
    {
        private PlaneCoefficient[][]? ReadSquaredSectionRoots(PlaneCell cell, PlaneField field, double roundoff)
        {
            var du = surface.DegreeU;
            var dv = surface.DegreeV;
            if (Math.Max(du, dv) is < 4 or > 12)
                return null;

            // Recover the field before trim extraction. A trim corner can
            // lie on the zero set, where the square-root recurrence is singular.
            var patch = ReadNaturalPlanePatch(cell, out var original);
            var data = ReadField(patch, field);
            var size = data.Max(value => Math.Abs(value.Value));
            if (!(size > roundoff && double.IsFinite(size)))
                return null;

            var countV = dv + 1;
            var cornerU = 0;
            var cornerV = 0;
            foreach (var u in new[] { 0, du })
            foreach (var v in new[] { 0, dv })
                if (Math.Abs(data[u * countV + v].Value) > Math.Abs(data[cornerU * countV + cornerV].Value))
                    (cornerU, cornerV) = (u, v);
            var sign = Math.Sign(data[cornerU * countV + cornerV].Value);
            if (Math.Abs(data[cornerU * countV + cornerV].Value) / size <= 64 * DropRoundoff)
                return null;

            var net = new double[du + 1, dv + 1];
            for (var i = 0; i <= du; i++)
            for (var j = 0; j <= dv; j++)
                net[i, j] = sign * data[Math.Abs(cornerU - i) * countV + Math.Abs(cornerV - j)].Value / size;
            var even = (du & 1) != 0 ? LowerDegree(net, alongU: true) : net;
            if ((dv & 1) != 0)
                even = LowerDegree(even, alongU: false);
            var minimumWeight = double.PositiveInfinity;
            foreach (var point in patch.Controls)
                minimumWeight = Math.Min(minimumWeight, point.Weight);
            var allowance = Math.Min(128 * DropRoundoff, 2 * roundoff * minimumWeight / size);
            var factor = Verify(0);
            if (factor is null)
                foreach (var offset in SquareOffsetCandidates(even))
                {
                    if (ReadCandidate(offset) is not { } estimate || estimate.Margin > 16 * allowance)
                        continue;
                    if (AcceptOffset(estimate))
                    {
                        factor = estimate;
                        break;
                    }
                    // Recovering the offset from the leading powers can lose
                    // a few bits. Try neighboring values and certify each net.
                    foreach (var step in new[] { -1, 1, -2, 2, -4, 4 })
                        if (ReadCandidate(offset + step * DropRoundoff) is { } neighbor && AcceptOffset(neighbor))
                        {
                            factor = neighbor;
                            break;
                        }
                    if (factor is not null)
                        break;
                }
            if (factor is not { } accepted)
                return null;
            if (accepted.Offset > 0)
                return [];

            var root = accepted.Root;
            var rootU = root.GetLength(0) - 1;
            var rootV = root.GetLength(1) - 1;
            var controls = new BandCoefficient[root.Length];
            for (var i = 0; i <= rootU; i++)
            for (var j = 0; j <= rootV; j++)
                controls[i * (rootV + 1) + j] = new(root[cornerU == 0 ? i : rootU - i, cornerV == 0 ? j : rootV - j]);
            if (cell.Bounds != original)
            {
                controls = ExtractAxis(controls, rootU + 1, rootV + 1, 0, SpanKnots(original.U, rootU),
                    cell.Bounds.Min.X, cell.Bounds.Max.X, alongU: true);
                controls = ExtractAxis(controls, rootU + 1, rootV + 1, 0, SpanKnots(original.V, rootV),
                    cell.Bounds.Min.Y, cell.Bounds.Max.Y, alongU: false);
            }
            var level = Math.Sqrt(-accepted.Offset);
            double[] levels = level == 0 ? [0] : [-level, level];
            var fields = new PlaneCoefficient[levels.Length][];
            var band = Math.BitIncrement(Math.Sqrt(accepted.Margin));
            for (var k = 0; k < levels.Length; k++)
            {
                var branch = Array.ConvertAll(controls, point => new BandCoefficient(point.Value - levels[k]));
                if (!RegularZeroBand(branch, rootU, rootV, band, 0))
                    return null;
                var coefficients = new Interval[rootU + 1][];
                for (var i = 0; i <= rootU; i++)
                {
                    coefficients[i] = new Interval[rootV + 1];
                    for (var j = 0; j <= rootV; j++)
                        coefficients[i][j] = branch[i * (rootV + 1) + j].Value;
                }

                var elevated = Elevate(coefficients, du, dv);
                var result = new PlaneCoefficient[data.Length];
                for (var i = 0; i <= du; i++)
                for (var j = 0; j <= dv; j++)
                {
                    var value = elevated[i][j];
                    result[i * countV + j] = new(value.Low + (value.High - value.Low) / 2);
                }
                fields[k] = result;
            }
            return fields;

            bool AcceptOffset((double[,] Root, double Offset, double Margin) candidate) =>
                candidate.Margin <= allowance && Math.Abs(candidate.Offset) > candidate.Margin;

            (double[,] Root, double Offset, double Margin)? Verify(double offset) =>
                ReadCandidate(offset) is { } candidate && candidate.Margin <= allowance ? candidate : null;

            (double[,] Root, double Offset, double Margin)? ReadCandidate(double offset)
            {
                var candidate = RecoverSquareRoot(even, offset);
                if (candidate is null)
                    return null;
                var reconstructed = Elevate(SquareNet(candidate), du, dv);
                var margin = 0d;
                for (var i = 0; i <= du; i++)
                for (var j = 0; j <= dv; j++)
                {
                    var observed = (Interval)(sign * data[Math.Abs(cornerU - i) * countV + Math.Abs(cornerV - j)].Value) / size;
                    margin = Math.Max(margin, (reconstructed[i][j] + offset - observed).Magnitude);
                }
                return (candidate, offset, margin);
            }
        }

        private static double[,] LowerDegree(double[,] net, bool alongU)
        {
            var order = net.GetLength(alongU ? 0 : 1) - 1;
            var lines = net.GetLength(alongU ? 1 : 0);
            var lower = alongU ? new double[order, lines] : new double[lines, order];
            for (var line = 0; line < lines; line++)
            {
                var previous = 0d;
                for (var i = 0; i < order; i++)
                {
                    var value = alongU ? net[i, line] : net[line, i];
                    previous = Math.FusedMultiplyAdd(-i, previous, order * value) / (order - i);
                    if (alongU)
                        lower[i, line] = previous;
                    else
                        lower[line, i] = previous;
                }
            }
            return lower;
        }

        private static double[,]? RecoverSquareRoot(double[,] net, double offset)
        {
            if (!(net[0, 0] - offset > 64 * DropRoundoff))
                return null;
            var u = (net.GetLength(0) - 1) / 2;
            var v = (net.GetLength(1) - 1) / 2;
            var result = new double[u + 1, v + 1];
            result[0, 0] = Math.Sqrt(net[0, 0] - offset);
            for (var i = 0; i <= u; i++)
            for (var j = 0; j <= v; j++)
            {
                if (i == 0 && j == 0)
                    continue;
                // The two terms containing Q[i,j] are linear because every
                // other term in this Bernstein product is already known.
                var value = net[i, j] - offset;
                for (var a = 0; a <= i; a++)
                for (var b = 0; b <= j; b++)
                    if ((a != 0 || b != 0) && (a != i || b != j))
                        value = Math.FusedMultiplyAdd(-result[a, b] * result[i - a, j - b],
                            ProductWeight(u, a, i - a) * ProductWeight(v, b, j - b), value);
                result[i, j] = value / (2 * result[0, 0] * ProductWeight(u, 0, i) * ProductWeight(v, 0, j));
                if (!double.IsFinite(result[i, j]) || Math.Abs(result[i, j]) > 1e6)
                    return null;
            }
            return result;
        }

        private static IEnumerable<double> SquareOffsetCandidates(double[,] net)
        {
            var u = net.GetLength(0) - 1;
            var v = net.GetLength(1) - 1;
            if (u > 0)
            {
                yield return ReadOffset(u, i => net[i, 0]);
                if (v > 0)
                    yield return ReadOffset(u, i => net[i, v]);
            }
            if (v > 0)
            {
                yield return ReadOffset(v, i => net[0, i]);
                if (u > 0)
                    yield return ReadOffset(v, i => net[u, i]);
            }

            static double ReadOffset(int degree, Func<int, double> read)
            {
                // The highest powers along an edge determine the square root
                // before the constant term is used. Verify it in Bernstein form.
                Span<double> differences = stackalloc double[degree + 1];
                Span<double> powers = stackalloc double[degree + 1];
                for (var i = 0; i <= degree; i++)
                    differences[i] = read(i);
                for (var i = 0; i <= degree; i++)
                {
                    powers[i] = RoundedBernstein.Binomial(degree, i) * differences[0];
                    for (var j = 0; j < degree - i; j++)
                        differences[j] = differences[j + 1] - differences[j];
                }

                if (!(powers[degree] > 64 * DropRoundoff))
                    return double.NaN;
                var half = degree / 2;
                Span<double> factor = stackalloc double[half + 1];
                factor[half] = Math.Sqrt(powers[degree]);
                for (var i = half - 1; i >= 0; i--)
                {
                    var value = powers[half + i];
                    for (var j = i + 1; j < half; j++)
                        value = Math.FusedMultiplyAdd(-factor[j], factor[half + i - j], value);
                    factor[i] = value / (2 * factor[half]);
                }
                return Math.FusedMultiplyAdd(-factor[0], factor[0], powers[0]);
            }
        }

        private static Interval[][] SquareNet(double[,] root)
        {
            var u = root.GetLength(0) - 1;
            var v = root.GetLength(1) - 1;
            var inputs = new Interval[u + 1][];
            var square = new Interval[2 * u + 1][];
            for (var i = 0; i <= u; i++)
            {
                inputs[i] = new Interval[v + 1];
                for (var j = 0; j <= v; j++)
                    inputs[i][j] = root[i, j];
            }
            for (var i = 0; i < square.Length; i++)
                square[i] = new Interval[2 * v + 1];
            for (var i = 0; i <= u; i++)
            for (var j = 0; j <= u; j++)
            {
                var weight = (Interval)RoundedBernstein.Binomial(u, i) * RoundedBernstein.Binomial(u, j) /
                    RoundedBernstein.Binomial(2 * u, i + j);
                var product = RoundedBernstein.Product(inputs[i], inputs[j]);
                for (var k = 0; k < product.Length; k++)
                    square[i + j][k] += weight * product[k];
            }
            return square;
        }

        private static Interval[][] Elevate(Interval[][] net, int u, int v)
        {
            var rows = net;
            if (net[0].Length != v + 1)
            {
                var onesV = new Interval[v + 2 - net[0].Length];
                Array.Fill(onesV, 1);
                rows = Array.ConvertAll(net, row => RoundedBernstein.Product(row, onesV));
            }
            if (rows.Length == u + 1)
                return rows;
            var onesU = new Interval[u + 2 - rows.Length];
            Array.Fill(onesU, 1);
            var result = new Interval[u + 1][];
            for (var i = 0; i <= u; i++)
                result[i] = new Interval[v + 1];
            var input = new Interval[rows.Length];
            for (var j = 0; j <= v; j++)
            {
                for (var i = 0; i < rows.Length; i++)
                    input[i] = rows[i][j];
                var column = RoundedBernstein.Product(input, onesU);
                for (var i = 0; i <= u; i++)
                    result[i][j] = column[i];
            }
            return result;
        }

        private static double ProductWeight(int degree, int a, int b) =>
            (double)RoundedBernstein.Binomial(degree, a) * RoundedBernstein.Binomial(degree, b) /
            RoundedBernstein.Binomial(2 * degree, a + b);

        private static double[] SpanKnots(ParameterInterval span, int degree)
        {
            var knots = new double[2 * (degree + 1)];
            knots.AsSpan(0, degree + 1).Fill(span.Min);
            knots.AsSpan(degree + 1).Fill(span.Max);
            return knots;
        }

        private readonly record struct BandCoefficient(Interval Value) : ISplineControl<BandCoefficient>
        {
            public static BandCoefficient Blend(BandCoefficient a, BandCoefficient b, double t) =>
                new(a.Value * (1 - (Interval)t) + b.Value * t);

            public static BandCoefficient Blend(BandCoefficient a, BandCoefficient b, double t, double from, double to)
            {
                if (t == from)
                    return a;
                if (t == to)
                    return b;
                var fraction = ((Interval)t - from) / ((Interval)to - from);
                return new(a.Value * (1 - fraction) + b.Value * fraction);
            }
        }

        private static bool RegularZeroBand(BandCoefficient[] net, int u, int v, double band, int depth)
        {
            // Exclude singular levels of the proposed root in the band where
            // rounding of the reconstructed square can affect the zero set.
            if (net.All(point => point.Value.Low > band) || net.All(point => point.Value.High < -band) ||
                DerivativeHasSign(net, u, v + 1, v + 1) || DerivativeHasSign(net, v, u + 1, 1))
                return true;
            if (depth == 12 || u == 0 && v == 0)
                return false;
            var alongU = u > 0 && (v == 0 || (depth & 1) == 0);
            var (left, right) = BisectControlGrid(net, u, v, alongU);
            return RegularZeroBand(left, u, v, band, depth + 1) && RegularZeroBand(right, u, v, band, depth + 1);

            static bool DerivativeHasSign(BandCoefficient[] controls, int degree, int lines, int stride)
            {
                if (degree == 0)
                    return false;
                var sign = 0;
                for (var line = 0; line < lines; line++)
                for (var i = 0; i < degree; i++)
                {
                    var at = (stride == 1 ? line * (degree + 1) : line) + i * stride;
                    var slope = controls[at + stride].Value - controls[at].Value;
                    var next = slope.Low > 0 ? 1 : slope.High < 0 ? -1 : 0;
                    if (next == 0 || sign != 0 && next != sign)
                        return false;
                    sign = next;
                }
                return true;
            }
        }
    }
}
