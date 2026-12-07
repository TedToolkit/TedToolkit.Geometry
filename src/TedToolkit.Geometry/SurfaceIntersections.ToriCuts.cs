namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private sealed partial class TorusPairSection
    {
        private void AddDomainCuts()
        {
            foreach (var u in ChartAngles(_first.Sweep))
                _cuts.Add(new(u, false));
            foreach (var v in ChartAngles(_first.Tube))
            {
                var (sin, cos) = PlanarConic.SinCos(v + _first.Phase);
                var radius = Math.FusedMultiplyAdd(_r, cos, _a);
                if (Math.Abs(radius) <= _roundoff)
                    continue;
                var center = _offset.Add(_toSecond.Z.Scale(_r * sin));
                foreach (var u in TorusCircleAngles(center, _toSecond.X.Scale(radius), _toSecond.Y.Scale(radius), _b, _s))
                    if (_sectionQuotients[SweepQuadrant(u)] is null)
                        Register(NormalizeSectionAngle(u), v);
                for (var quarter = 0; quarter < _sectionQuotients.Length; quarter++)
                    if (_sectionQuotients[quarter] is { } quotient)
                        foreach (var u in QuotientSweepAngles(quotient, quarter, TubeHalfAngle(v)))
                            Register(u, v);
            }

            var origin = _toFirst.Origin.Divide(_scale);
            foreach (var u in ChartAngles(_second.Sweep))
            {
                var radial = Across(_toFirst.X, _toFirst.Y, u);
                RegisterCircle(origin.Add(radial.Scale(_b)), radial.Scale(_s), _toFirst.Z.Scale(_s));
            }
            foreach (var v in ChartAngles(_second.Tube))
            {
                var (sin, cos) = PlanarConic.SinCos(v + _second.Phase);
                var radius = Math.FusedMultiplyAdd(_s, cos, _b);
                if (Math.Abs(radius) > _roundoff)
                    RegisterCircle(origin.Add(_toFirst.Z.Scale(_s * sin)), _toFirst.X.Scale(radius), _toFirst.Y.Scale(radius));
            }

            foreach (var v in PoleTubes(_second, _b, _s))
                if (v <= _second.Tube + AngularRoundoff)
                    RegisterFirstPoint(origin.Add(_toFirst.Z.Scale(_s * Math.Sin(v + _second.Phase))));
            foreach (var v in _firstPoles)
            {
                if (v > _first.Tube + AngularRoundoff)
                    continue;
                var point = SecondPoint(0, v);
                var sheet = SecondSheet(point);
                if (SecondGap(point, sheet) > _roundoff)
                    continue;
                var uv = SecondAngles(point, sheet);
                if (double.Hypot(point.X, point.Y) <= _roundoff)
                    uv = new(0, uv.Y);
                if (InsideSecond(uv))
                    AddPoint(new(0, v), uv);
            }

            void RegisterCircle(Vector3d center, Vector3d x, Vector3d y)
            {
                foreach (var angle in TorusCircleAngles(center, x, y, _a, _r))
                    RegisterFirstPoint(center.Add(Across(x, y, angle)));
            }
        }

        private void RegisterFirstPoint(Vector3d point)
        {
            var radial = double.Hypot(point.X, point.Y);
            if (radial <= _roundoff)
                return;
            Add(1);
            if (_a < _r)
                Add(-1);

            void Add(int sheet)
            {
                var radius = Math.FusedMultiplyAdd(sheet, radial, -_a);
                if (Math.Abs(double.Hypot(radius, point.Z) - _r) <= 16 * _roundoff)
                    Register(NormalizeSectionAngle(Math.Atan2(sheet * point.Y, sheet * point.X)),
                        NormalizeSectionAngle(Math.Atan2(point.Z, radius) - _first.Phase));
            }
        }

        private void Register(double u, double v)
        {
            u = SnapMeridianStation(u, v);
            if (u > _first.Sweep + AngularRoundoff || v > _first.Tube + AngularRoundoff)
                return;
            _stations.Add(new(u, v));
            _cuts.Add(new(u, false));
        }

        private static IEnumerable<double> ChartAngles(double width)
        {
            yield return 0;
            for (var angle = Math.PI / 2; angle < width; angle += Math.PI / 2)
                yield return angle;
            if (width < Math.Tau)
                yield return width;
        }
    }
}
