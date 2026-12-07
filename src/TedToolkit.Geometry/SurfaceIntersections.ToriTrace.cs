namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private sealed partial class TorusPairSection
    {
        private void TraceSections()
        {
            SnapRadialCuts(_cuts, _first.Sweep);
            if (_first.Sweep == Math.Tau)
                _cuts.Add(new(Math.Tau, _cuts.Any(cut => cut.Angle == 0 && cut.SplitsChart)));
            var cuts = SortCircleCuts(_cuts).Where(cut => cut.Angle <= _first.Sweep).ToArray();
            for (var i = 1; i < cuts.Length; i++)
            {
                var u = new ParameterInterval(cuts[i - 1].Angle, cuts[i].Angle);
                var roots = TubeAngles(u.Midpoint);
                for (var branch = 0; branch < roots.Length; branch++)
                {
                    var v = roots[branch];
                    if (v > _first.Tube + AngularRoundoff || IsFirstPole(v))
                        continue;
                    var point = SecondPoint(u.Midpoint, v);
                    var sheet = SecondSheet(point);
                    if (InsideSecond(SecondAngles(point, sheet)))
                        Fit(u, branch, roots.Length, v, sheet, cuts[i - 1].SplitsChart, cuts[i].SplitsChart);
                }
            }

            foreach (var cut in cuts)
            {
                if (IsCommonMeridian(cut.Angle))
                    continue;
                foreach (var v in EndpointAngles(cut.Angle, cut.SplitsChart))
                {
                    if (v > _first.Tube + AngularRoundoff || IsFirstPole(v))
                        continue;
                    var point = SecondPoint(cut.Angle, v);
                    var sheet = SecondSheet(point);
                    var b = SecondAngles(point, sheet);
                    if (double.Hypot(point.X, point.Y) <= _roundoff)
                        b = new(0, b.Y);
                    if (InsideSecond(b))
                        AddPoint(new(cut.Angle, v), b);
                }
            }
        }

        private double[] TubeAngles(double u, bool stationary = false)
        {
            var radial = Across(_toSecond.X, _toSecond.Y, u);
            var center = _offset.Add(radial.Scale(_a));
            var angles = (SectionQuotientAngles(u, stationary) ??
                    TorusCircleAngles(center, radial.Scale(_r), _toSecond.Z.Scale(_r), _b, _s, stationary))
                .Select(angle => new CircleCut(NormalizeSectionAngle(angle - _first.Phase), false)).ToList();
            if (!stationary)
                angles.RemoveAll(cut => !OnSecond(u, cut.Angle));
            return SortCircleCuts(angles).Select(cut => cut.Angle).ToArray();
        }

        private double[] EndpointAngles(double u, bool turn)
        {
            var angles = TubeAngles(u).ToList();
            if (!IsCommonMeridian(u))
                foreach (var station in _stations)
                    if (AngleDistance(u, station.X) <= AngularRoundoff && OnSecond(u, station.Y))
                        angles.Add(station.Y);
            if (turn)
                foreach (var angle in TubeAngles(u, stationary: true))
                {
                    if (!OnSecond(u, angle))
                        continue;
                    var joinRadius = Math.Min(1e-5, _tolerance / (_scale * _r));
                    angles.RemoveAll(root => AngleDistance(root, angle) <= joinRadius);
                    angles.Add(angle);
                }
            return SortCircleCuts(angles.Select(angle => new CircleCut(angle, false)).ToList()).Select(cut => cut.Angle).ToArray();
        }

        private void Fit(ParameterInterval u, int index, int count, double middleV, int sheet, bool startTurn, bool endTurn)
        {
            var middleB = SecondAngles(SecondPoint(u.Midpoint, middleV), sheet);
            var first = SectionPatch.At(_first.Form, _first.Coordinates(u.Midpoint, middleV));
            var second = SectionPatch.At(_second.Form, _second.Coordinates(middleB.X, middleB.Y));
            var nearStart = u.Evaluate(1e-5);
            var nearEnd = u.Evaluate(1 - 1e-5);
            var vStart = EndTube(u.Min, nearStart, startTurn);
            var vEnd = EndTube(u.Max, nearEnd, endTurn);
            var bStart = EndSecond(u.Min, nearStart, vStart);
            var bEnd = EndSecond(u.Max, nearEnd, vEnd);
            var fit = new SectionTraceFit(_first.Frame.Origin, _tolerance);
            fit.FitPatch(first, second, u, fraction =>
            {
                var sweep = TraceAngle(u, fraction, startTurn, endTurn);
                var guess = Math.FusedMultiplyAdd(fraction, vEnd - vStart, vStart);
                var tube = fraction == 0 ? vStart : fraction == 1 ? vEnd : InnerTube(sweep, guess);
                var other = fraction == 0 ? bStart : fraction == 1 ? bEnd : SecondAngles(SecondPoint(sweep, tube), sheet);
                return new(first.Active.Clamp(_first.Coordinates(sweep, tube)), second.Active.Clamp(
                    _second.Coordinates(Around(other.X, middleB.X), Around(other.Y, middleB.Y))));
            });
            var result = fit.Build();
            _curves.Add(new(result.Curve, result.First, result.Second, Math.Max(result.FirstBound, result.SecondBound), false));

            double EndTube(double sweep, double inward, bool turn)
            {
                var near = InnerTube(inward, middleV);
                var candidates = EndpointAngles(sweep, turn);
                if (candidates.Length == 0)
                    throw new ArithmeticException($"A torus section has no endpoint at sweep {sweep:R}.");
                return Around(candidates.MinBy(angle => AngleDistance(angle, near)), middleV);
            }

            Point2d EndSecond(double sweep, double inward, double tube)
            {
                var point = SecondPoint(sweep, tube);
                var angles = SecondAngles(point, sheet);
                if (double.Hypot(point.X, point.Y) > _roundoff)
                    return angles;
                var close = SecondAngles(SecondPoint(inward, InnerTube(inward, middleV)), sheet);
                return new(close.X, angles.Y);
            }

            double InnerTube(double sweep, double guess)
            {
                var roots = TubeAngles(sweep);
                if (roots.Length == 0)
                    throw new ArithmeticException($"A torus section has no interior root at sweep {sweep:R}.");
                var angle = roots.Length == count ? roots[index] : roots.MinBy(angle => AngleDistance(angle, guess));
                return Around(angle, middleV);
            }
        }

        private bool IsFirstPole(double angle) => _firstPoles.Any(pole => AngleDistance(angle, pole) <= AngularRoundoff);

        private bool OnSecond(double u, double v)
        {
            var point = SecondPoint(u, v);
            return SecondGap(point, SecondSheet(point)) <= 8 * _roundoff;
        }
    }
}
