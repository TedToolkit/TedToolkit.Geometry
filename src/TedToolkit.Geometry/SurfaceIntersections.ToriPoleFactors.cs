namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private sealed partial class TorusPairSection
    {
        private PoleFactor PoleRoot(double tube)
        {
            if (_a == _r)
                return new(0, true);
            return TubeHalfAngle(tube);
        }

        private PoleFactor TubeHalfAngle(double tube)
        {
            var (sin, cos) = PlanarConic.SinCos((tube + _first.Phase) / 2);
            return Math.Abs(cos) >= Math.Abs(sin) ? new((decimal)(sin / cos), false) : new((decimal)(cos / sin), true);
        }

        private static decimal[][] RemovePoleFactor(decimal[][] tube, PoleFactor pole)
        {
            // Use the reciprocal half-angle coordinate near v = pi. A collapsed
            // latitude is a fixed root for every sweep and can be multiple.
            var columns = pole.Reciprocal ? tube.Reverse().ToArray() : tube;
            var removed = false;
            while (columns.Length > 1)
            {
                var quotient = new decimal[columns.Length - 1][];
                quotient[^1] = columns[^1];
                for (var i = quotient.Length - 2; i >= 0; i--)
                    quotient[i] = AddProduct(columns[i + 1], quotient[i + 1], pole.Root);
                var remainder = AddProduct(columns[0], quotient[0], pole.Root);
                var magnitude = columns.Max(row => row.Max(Math.Abs));
                if (remainder.Max(Math.Abs) > 0.0000000000001m * magnitude)
                    break;
                columns = quotient;
                removed = true;
            }
            if (!removed)
                return tube;
            return pole.Reciprocal ? columns.Reverse().ToArray() : columns;
        }

        private void AddPoleJoinCuts(int quarter, decimal[][] tube)
        {
            if (tube.Length <= 1)
                return;
            foreach (var angle in _sharedPoles)
                foreach (var u in QuotientSweepAngles(tube, quarter, PoleRoot(angle)))
                    if (u <= _first.Sweep + AngularRoundoff)
                        _cuts.Add(new(u, true));
        }

        private static IEnumerable<double> QuotientSweepAngles(decimal[][] tube, int quarter, PoleFactor angle)
        {
            var limit = (decimal)Math.Tan(Math.PI / 8);
            var rows = angle.Reciprocal ? tube.Reverse().ToArray() : tube;
            var p = rows[^1].ToArray();
            for (var i = rows.Length - 2; i >= 0; i--)
                p = AddProduct(rows[i], p, angle.Root);
            foreach (var root in RealRoots(p, -limit, limit))
                yield return NormalizeSectionAngle(quarter * (Math.PI / 2) + 2 * Math.Atan((double)root));
        }

        private static decimal[] AddProduct(decimal[] row, decimal[] product, decimal scale) =>
            Sum(row, Array.ConvertAll(product, coefficient => coefficient * scale));

        private readonly record struct PoleFactor(decimal Root, bool Reciprocal);
    }
}
