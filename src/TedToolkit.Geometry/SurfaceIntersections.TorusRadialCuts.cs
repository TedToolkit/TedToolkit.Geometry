namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private sealed partial class TorusRadialSection
    {
        private readonly List<CircleCut> _cuts = [];
        private readonly List<(double Sweep, double Tube)> _stations = [];
        private readonly List<double> _turns = [];
        private readonly List<double> _poleTubes = [];
        private double Major => _major / _scale;
        private double Minor => _minor / _scale;

        private void AddDomainCuts()
        {
            _cuts.Add(new(0, false));
            if (_sweep < Math.Tau)
                _cuts.Add(new(_sweep, false));
            for (var quarter = ConicSplineForm.QuarterTurn; quarter < _sweep; quarter += ConicSplineForm.QuarterTurn)
                _cuts.Add(new(quarter, false));
            AddTorusLatitude(0);
            if (_tube < Math.Tau)
                AddTorusLatitude(_tube);
            for (var quarter = ConicSplineForm.QuarterTurn; quarter < _tube; quarter += ConicSplineForm.QuarterTurn)
                AddTorusLatitude(quarter);
            AddRadialLatitude(_radial.Heights.Min);
            AddRadialLatitude(_radial.Heights.Max);
            AddRadialMeridian(0);
            if (_radial.Width < Math.Tau)
                AddRadialMeridian(_radial.Width);
            for (var quarter = ConicSplineForm.QuarterTurn; quarter < _radial.Width; quarter += ConicSplineForm.QuarterTurn)
                AddRadialMeridian(quarter);
            var apex = ApexHeight(_radial);
            if (double.IsFinite(apex) && SectionContains(_radial.Heights, apex))
                RegisterTorusPoint(_toTorus.Point(new(0, 0, apex)).OffsetFrom(default).Divide(_scale));
            AddTorusPoles();
        }

        private void AddTorusLatitude(double tube, bool turn = false)
        {
            var (s, c) = PlanarConic.SinCos(tube + _phase);
            var radius = Math.FusedMultiplyAdd(_minor, c, _major);
            if (Math.Abs(radius) <= _roundoff)
                return;
            if (_parallelCylinder)
            {
                AddParallelLatitude(tube, radius, turn);
                return;
            }
            var center = _toRadial.Point(new(0, 0, _minor * s));
            foreach (var root in CircleQuadricAngles(EncodePoint(center), EncodeDirection(_toRadial.X).Scale(radius / _scale),
                EncodeDirection(_toRadial.Y).Scale(radius / _scale)))
                RegisterStation(NormalizeSectionAngle(root), tube, turn);
        }

        private void AddRadialLatitude(double height)
        {
            var radius = _radial.Radius(height);
            if (!(radius > 0))
                return;
            var center = _toTorus.Point(new(0, 0, height)).OffsetFrom(default).Divide(_scale);
            var x = _toTorus.X.Scale(radius / _scale);
            var y = _toTorus.Y.Scale(radius / _scale);
            foreach (var contact in TorusCircleAngles(center, x, y, Major, Minor))
            {
                var (s, c) = Math.SinCos(contact);
                RegisterTorusPoint(center.Add(x.Scale(c)).Add(y.Scale(s)));
            }
        }

        private void AddRadialMeridian(double angle)
        {
            var (s, c) = PlanarConic.SinCos(angle);
            var p0 = _toTorus.Point(new(_radial.Radius(_radial.Heights.Min) * c, _radial.Radius(_radial.Heights.Min) * s,
                _radial.Heights.Min)).OffsetFrom(default).Divide(_scale);
            var p1 = _toTorus.Point(new(_radial.Radius(_radial.Heights.Max) * c, _radial.Radius(_radial.Heights.Max) * s,
                _radial.Heights.Max)).OffsetFrom(default).Divide(_scale);
            var center = p0.Add(p1).Scale(.5);
            var step = p1.Subtract(p0).Scale(.5);
            var a = center.LengthSquared + (Major - Minor) * (Major + Minor);
            var b = 2 * center.Dot(step);
            var c2 = step.LengthSquared;
            var r2 = 4 * Major * Major;
            var xy = 2 * Major * double.Hypot(center.X, center.Y);
            Span<double> coefficients =
            [
                (a - xy) * (a + xy),
                2 * a * b - 2 * r2 * (center.X * step.X + center.Y * step.Y),
                b * b + 2 * a * c2 - r2 * (step.X * step.X + step.Y * step.Y),
                2 * b * c2,
                c2 * c2,
            ];
            Span<double> roots = stackalloc double[4];
            var count = PolynomialRoots.IsolateBounded(coefficients, -1, 1, roots);
            foreach (var root in roots[..count])
                RegisterTorusPoint(center.Add(step.Scale(root)));
        }

        private void RegisterTorusPoint(Vector3d point)
        {
            var radius = double.Hypot(point.X, point.Y);
            if (radius <= _roundoff / _scale)
                return;
            Add(1);
            if (_major < _minor)
                Add(-1);

            void Add(int sign)
            {
                var x = Math.FusedMultiplyAdd(sign, radius, -Major);
                if (Math.Abs(double.Hypot(x, point.Z) - Minor) > 96 * AngularRoundoff)
                    return;
                var u = NormalizeSectionAngle(Math.Atan2(sign * point.Y, sign * point.X));
                var v = NormalizeSectionAngle(Math.Atan2(point.Z, x) - _phase);
                RegisterStation(u, v);
            }
        }

        private void RegisterStation(double u, double v, bool turn = false)
        {
            if (u > _sweep + AngularRoundoff)
                return;
            if (v <= _tube + AngularRoundoff)
            {
                _stations.Add((u, v));
                _cuts.Add(new(u, turn));
            }
        }

        private void AddTorusPoles()
        {
            if (_major > _minor)
                return;
            var h = _major == _minor ? 0 : CircularLineIntersection.HalfChordLength(_minor, _major);
            Add(h);
            if (h > 0)
                Add(-h);

            void Add(double height)
            {
                var v = NormalizeSectionAngle(Math.Atan2(height, -_major) - _phase);
                var local = RadialPoint(0, v);
                if (SupportGap(local) > _roundoff)
                    return;
                _poleTubes.Add(v);
                if (v <= _tube + AngularRoundoff)
                    AddContact(0, v);
            }
        }

        private double SupportGap(Point3d local) =>
            Math.Abs(double.Hypot(local.X, local.Y) - Math.Abs(_radial.Radius(local.Z)));

        private Vector3d EncodePoint(Point3d p) => new(p.X / _scale, p.Y / _scale, _radial.Radius(p.Z) / _scale);

        private Vector3d EncodeDirection(Vector3d v) => new(v.X, v.Y, _radial.Slope * v.Z);
    }
}
