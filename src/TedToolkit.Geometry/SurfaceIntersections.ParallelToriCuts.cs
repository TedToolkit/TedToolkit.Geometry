using System.Globalization;

namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private sealed partial class ParallelTorusSection
    {
        private double[] HeightCuts(ParameterInterval range)
        {
            if (range.Length == 0)
                return [range.Min];

            var heights = new List<double> { range.Min, range.Max };
            AddTubeCuts(_first, _profileA);
            AddTubeCuts(_second, _profileB);
            var center = Decimal(range.Midpoint);
            var half = Decimal(range.Length / 2);
            var first = Radicand(_profileA, center, half);
            var second = Radicand(_profileB, center, half);
            var distance = Decimal(_distance);
            var a = Decimal(_profileA.Major);
            var b = Decimal(_profileB.Major);
            for (var sign = -1; sign <= 1; sign += 2)
            for (var bound = -1; bound <= 1; bound += 2)
                Solve(a + sign * b + bound * distance, 0, 1, sign);

            foreach (var angle in ChartAngles(_first.Sweep))
            {
                var projection = Decimal(SweepProjection(angle, _alongA));
                var offset = distance * projection;
                Solve(distance * distance + (a - b) * (a + b) - 2 * offset * a + first[0] - second[0],
                    first[1] - second[1], 2 * (a - offset), -2 * b);
            }
            foreach (var angle in ChartAngles(_second.Sweep))
            {
                var projection = Decimal(-SweepProjection(angle, _alongB));
                var offset = distance * projection;
                Solve(distance * distance + (b - a) * (b + a) - 2 * offset * b + second[0] - first[0],
                    second[1] - first[1], -2 * a, 2 * (b - offset));
            }

            heights.Sort();
            var distinct = new List<double> { range.Min };
            foreach (var height in heights)
                if (height > distinct[^1] + _roundoff && height < range.Max - _roundoff)
                    distinct.Add(height);
            distinct.Add(range.Max);
            return distinct.ToArray();

            void Solve(decimal constant, decimal slope, decimal aFactor, decimal bFactor)
            {
                // An event has the form C + a√A + b√B = 0. Eliminating the
                // two signs leaves a quartic, with A and B quadratic in height.
                var c2 = new[] { constant * constant, 2 * constant * slope, slope * slope };
                var aa = aFactor * aFactor;
                var bb = bFactor * bFactor;
                if (aFactor == 0 || bFactor == 0 || (constant == 0 && slope == 0))
                {
                    var oneRadical = Enumerable.Range(0, 3).Select(i => c2[i] - aa * first[i] - bb * second[i]);
                    if (constant == 0 && slope == 0)
                        oneRadical = Enumerable.Range(0, 3).Select(i => aa * first[i] - bb * second[i]);
                    AddRoots(oneRadical.ToArray());
                    return;
                }
                if (first.AsSpan().SequenceEqual(second))
                {
                    var add = (aFactor + bFactor) * (aFactor + bFactor);
                    var subtract = (aFactor - bFactor) * (aFactor - bFactor);
                    AddRoots(Enumerable.Range(0, 3).Select(i => c2[i] - add * first[i]).ToArray());
                    AddRoots(Enumerable.Range(0, 3).Select(i => c2[i] - subtract * first[i]).ToArray());
                    return;
                }
                var difference = Enumerable.Range(0, 3).Select(i => c2[i] + aa * first[i] - bb * second[i]).ToArray();
                var quartic = new decimal[5];
                for (var i = 0; i < 3; i++)
                for (var j = 0; j < 3; j++)
                    quartic[i + j] += difference[i] * difference[j] - 4 * aa * c2[i] * first[j];
                AddRoots(quartic);
            }

            void AddRoots(decimal[] coefficients)
            {
                Span<double> roots = stackalloc double[8];
                var values = Array.ConvertAll(coefficients, value => (double)value);
                var count = PolynomialRoots.IsolateBounded(values, -1, 1, roots);
                foreach (var root in roots[..count])
                    Add(range.Evaluate((root + 1) / 2));
            }

            void AddTubeCuts(TorusSectionChart chart, HeightProfile profile)
            {
                Add(profile.Center - profile.Minor);
                Add(profile.Center + profile.Minor);
                foreach (var angle in ChartAngles(chart.Tube))
                    Add(Math.FusedMultiplyAdd(profile.AxisSign * profile.Minor, Math.Sin(chart.Phase + angle), profile.Center));
                if (profile.Major <= profile.Minor)
                {
                    var rise = CircularLineIntersection.HalfChordLength(profile.Minor, profile.Major);
                    Add(profile.Center - rise);
                    Add(profile.Center + rise);
                }
            }

            void Add(double height)
            {
                if (range.Min + _roundoff < height && height < range.Max - _roundoff)
                    heights.Add(height);
            }
        }

        private static decimal[] Radicand(HeightProfile profile, decimal center, decimal half)
        {
            var height = center - Decimal(profile.Center);
            var radius = Decimal(profile.Minor);
            return [(radius - height) * (radius + height), -2 * half * height, -half * half];
        }

        private static IEnumerable<double> ChartAngles(double width)
        {
            yield return 0;
            for (var quarter = 1; quarter < 4 && quarter * ConicSplineForm.QuarterTurn < width; quarter++)
                yield return quarter * ConicSplineForm.QuarterTurn;
            if (width < Math.Tau)
                yield return width;
        }

        private static double SweepProjection(double angle, Vector3d along)
        {
            var (sin, cos) = PlanarConic.SinCos(angle);
            return Math.FusedMultiplyAdd(cos, along.X, sin * along.Y);
        }

        private static decimal Decimal(double value) =>
            decimal.Parse(value.ToString("G17", CultureInfo.InvariantCulture), NumberStyles.Float, CultureInfo.InvariantCulture);
    }
}
