namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private sealed partial class TorusPairSection
    {
        private readonly List<(double Angle, bool Tangent)> _meridians = [];
        private readonly decimal[][]?[] _sectionQuotients = new decimal[4][][];
        private static readonly decimal[][][][] HalfAngleQuarterMaps = Enumerable.Range(0, 5).Select(degree =>
            new[]
            {
                QuarterMap(degree, [0, 1], [1]),
                QuarterMap(degree, [1, 1], [1, -1]),
                QuarterMap(degree, [1], [0, -1]),
                QuarterMap(degree, [-1, 1], [1, 1]),
            }).ToArray();

        private bool IsCommonMeridian(double u) =>
            _meridians.Any(meridian => AngleDistance(meridian.Angle, u) <= AngularRoundoff);

        private double SnapMeridianStation(double u, double v)
        {
            foreach (var meridian in _meridians)
            {
                var delta = AngleDistance(u, meridian.Angle);
                if (delta > 1e-6)
                    continue;
                var radius = Math.Abs(Math.FusedMultiplyAdd(_r, Math.Cos(v + _first.Phase), _a));
                if (delta * radius > _tolerance / (_scale * 4))
                    continue;
                // The circle-to-torus equation can split a double root at a
                // common meridian. Keep nearby roots of the remaining branches.
                var quotient = SectionQuotientAngles(u, false);
                if (quotient is not null && !quotient.Any(root => AngleDistance(root - _first.Phase, v) <= 64 * AngularRoundoff))
                    return meridian.Angle;
            }
            return u;
        }

        private void FindCommonMeridians()
        {
            var n = _toFirst.Z;
            var o = _toFirst.Origin.Divide(_scale);
            var candidates = new List<CircleCut>();
            // A circle on a torus is a meridian, a latitude, or a Villarceau
            // circle. Their planes or centers give the candidate azimuths.
            AddCircularRoots(candidates, 0, n.Y, -n.X);
            AddCircularRoots(candidates, 0, n.X, n.Y);
            AddCircularRoots(candidates, o.Dot(n) / _a, n.X, n.Y);
            foreach (var candidate in SortCircleCuts(candidates))
            {
                var u = candidate.Angle;
                var tangent = true;
                var onSupport = true;
                for (var i = 0; i < 5; i++)
                {
                    // The implicit residual restricted to the circle has
                    // trigonometric degree two.
                    var v = i * (Math.Tau / 5) - _first.Phase;
                    var point = SecondPoint(u, v);
                    var sheet = SecondSheet(point);
                    onSupport &= SecondGap(point, sheet) <= _roundoff;
                    var angles = SecondAngles(point, sheet);
                    tangent &= IsTangent(u, v, angles);
                }
                if (onSupport)
                {
                    _meridians.Add((u, tangent));
                    if (u <= _first.Sweep + AngularRoundoff)
                        _cuts.Add(new(u, false));
                }
            }
        }

        private decimal[][] RemoveSingularFactors(int quarter, decimal[][] tube)
        {
            var original = tube;
            var center = quarter * (Math.PI / 2);
            foreach (var meridian in _meridians)
            {
                var delta = Math.IEEERemainder(meridian.Angle - center, Math.Tau);
                if (Math.Abs(delta) > Math.PI / 4 + AngularRoundoff)
                    continue;
                var root = (decimal)Math.Tan(delta / 2);
                var count = meridian.Tangent ? 2 : 1;
                for (var i = 0; i < count; i++)
                    tube = Array.ConvertAll(tube, row => DivideSweepFactor(row, root));
            }
            foreach (var pole in _sharedPoles)
                tube = RemovePoleFactor(tube, PoleRoot(pole));
            if (tube != original)
            {
                _sectionQuotients[quarter] = tube;
                AddPoleJoinCuts(quarter, tube);
            }
            return tube;
        }

        private static decimal[] DivideSweepFactor(decimal[] row, decimal root)
        {
            if (row.Length <= 1)
                return [0];
            var quotient = new decimal[row.Length - 1];
            quotient[^1] = row[^1];
            for (var i = quotient.Length - 2; i >= 0; i--)
                quotient[i] = row[i + 1] + root * quotient[i + 1];
            return quotient;
        }

        private List<double>? SectionQuotientAngles(double u, bool stationary)
        {
            var quadrant = SweepQuadrant(u);
            if (_sectionQuotients[quadrant] is not { } rows)
                return null;
            var sweep = (decimal)Math.Tan(Math.IEEERemainder(u - quadrant * (Math.PI / 2), Math.Tau) / 2);
            Span<decimal> quartic = stackalloc decimal[5];
            quartic.Clear();
            for (var i = 0; i < rows.Length; i++)
                for (var j = rows[i].Length - 1; j >= 0; j--)
                    quartic[i] = quartic[i] * sweep + rows[i][j];
            var angles = new List<double>();
            var limit = Math.Tan(Math.PI / 8);
            Span<double> coefficients = stackalloc double[5];
            Span<double> derivative = stackalloc double[5];
            Span<double> roots = stackalloc double[8];
            var degree = rows.Length - 1;
            for (var q = 0; q < 4; q++)
            {
                coefficients.Clear();
                for (var i = 0; i <= degree; i++)
                {
                    var basis = HalfAngleQuarterMaps[degree][q][i];
                    for (var j = 0; j < basis.Length; j++)
                        coefficients[j] += (double)(quartic[i] * basis[j]);
                }
                if (stationary)
                {
                    // Differentiate after restoring the half-angle denominator.
                    for (var i = 0; i <= degree; i++)
                        derivative[i] = (i < degree ? (i + 1) * coefficients[i + 1] : 0) +
                            (i > 0 ? (i - 1 - degree) * coefficients[i - 1] : 0);
                    derivative[..(degree + 1)].CopyTo(coefficients);
                }
                var count = PolynomialRoots.IsolateBounded(coefficients[..(degree + 1)], -limit, limit, roots);
                foreach (var root in roots[..count])
                    angles.Add(q * (Math.PI / 2) + 2 * Math.Atan(root));
            }
            return angles;
        }

        private static int SweepQuadrant(double u) => (int)Math.Round(NormalizeSectionAngle(u) / (Math.PI / 2)) % 4;

        private static decimal[][] QuarterMap(int degree, decimal[] numerator, decimal[] denominator)
        {
            var powers = new decimal[degree + 1][];
            for (var i = 0; i < powers.Length; i++)
            {
                var term = new decimal[] { 1 };
                for (var j = 0; j < degree; j++)
                    term = Product(term, j < i ? numerator : denominator);
                powers[i] = term;
            }
            return powers;
        }

        private void AddCommonMeridians()
        {
            foreach (var meridian in _meridians)
            {
                if (meridian.Angle > _first.Sweep + AngularRoundoff)
                    continue;
                var u = Math.Min(meridian.Angle, _first.Sweep);
                var cuts = ChartAngles(_first.Tube).Concat(_firstPoles).Concat(TubeAngles(u))
                    .Select(angle => new CircleCut(angle, false)).ToList();
                foreach (var v in _stations.Where(station => AngleDistance(station.X, u) <= AngularRoundoff).Select(station => station.Y))
                    cuts.Add(new(v, false));
                SnapRadialCuts(cuts, _first.Tube);
                if (_first.Tube == Math.Tau)
                    cuts.Add(new(Math.Tau, false));
                var stations = SortCircleCuts(cuts).Where(cut => cut.Angle <= _first.Tube).ToArray();
                for (var i = 1; i < stations.Length; i++)
                {
                    var range = new ParameterInterval(stations[i - 1].Angle, stations[i].Angle);
                    var mid = SecondPoint(u, range.Midpoint);
                    var sheet = SecondSheet(mid);
                    var uv = SecondAngles(mid, sheet);
                    if (!InsideSecond(uv))
                        continue;
                    var first = SectionPatch.At(_first.Form, _first.Coordinates(u, range.Midpoint));
                    var second = SectionPatch.At(_second.Form, _second.Coordinates(uv.X, uv.Y));
                    var fit = new SectionTraceFit(_first.Frame.Origin, _tolerance);
                    fit.FitPatch(first, second, range, fraction =>
                    {
                        var v = range.Evaluate(fraction);
                        var p = SecondPoint(u, v);
                        var other = SecondAngles(p, sheet);
                        if (double.Hypot(p.X, p.Y) <= _roundoff)
                        {
                            var inward = range.Evaluate(Math.Clamp(fraction, 1e-6, 1 - 1e-6));
                            other = new(SecondAngles(SecondPoint(u, inward), sheet).X, other.Y);
                        }
                        return new(first.Active.Clamp(_first.Coordinates(u, v)),
                            second.Active.Clamp(_second.Coordinates(Around(other.X, uv.X), Around(other.Y, uv.Y))));
                    });
                    var result = fit.Build();
                    _curves.Add(new(result.Curve, result.First, result.Second, Math.Max(result.FirstBound, result.SecondBound), meridian.Tangent));
                }

                foreach (var cut in stations)
                {
                    var p = SecondPoint(u, cut.Angle);
                    var other = SecondAngles(p, SecondSheet(p));
                    if (double.Hypot(p.X, p.Y) <= _roundoff)
                        other = new(0, other.Y);
                    if (InsideSecond(other))
                        AddPoint(new(u, cut.Angle), other);
                }
            }
        }

        private bool IsTangent(double u, double v, Point2d other)
        {
            var (a, b) = PlanarConic.SinCos(v + _first.Phase);
            var n = Across(_toSecond.X, _toSecond.Y, u).Scale(b).Add(_toSecond.Z.Scale(a));
            var (s, c) = PlanarConic.SinCos(other.Y + _second.Phase);
            var (sin, cos) = PlanarConic.SinCos(other.X);
            return n.Cross(new(c * cos, c * sin, s)).Length <= 32 * AngularRoundoff;
        }
    }
}
