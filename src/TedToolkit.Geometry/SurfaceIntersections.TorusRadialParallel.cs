namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private sealed partial class TorusRadialSection
    {
        private bool _parallelCylinder;
        private double CylinderRadius => _radial.Radius(0);
        private double CylinderOffset => double.Hypot(_toTorus.Origin.X, _toTorus.Origin.Y);
        private double CylinderAzimuth => Math.Atan2(_toTorus.Origin.Y, _toTorus.Origin.X);

        private bool TryParallelCylinderContact()
        {
            var distance = CylinderOffset;
            var radius = CylinderRadius;
            var torusInner = Math.Max(0, _major - _minor);
            var torusOuter = _major + _minor;
            var cylinderInner = Math.Abs(distance - radius);
            var cylinderOuter = distance + radius;
            if (cylinderInner - torusOuter > _roundoff || torusInner - cylinderOuter > _roundoff)
                return true;
            var outer = cylinderInner == torusOuter;
            var inner = cylinderOuter == torusInner;
            if (!outer && !inner)
                return false;

            var sweep = NormalizeSectionAngle(CylinderAzimuth + (outer && radius > distance ? Math.PI : 0));
            var tube = NormalizeSectionAngle((outer ? 0 : Math.PI) - _phase);
            if (sweep <= _sweep + AngularRoundoff && tube <= _tube + AngularRoundoff)
                AddContact(sweep, tube);
            return true;
        }

        private void AddParallelLatitude(double tube, double radius, bool turn)
        {
            var rho = radius / _scale;
            var cylinder = CylinderRadius / _scale;
            var offset = CylinderOffset / _scale;
            var projection = Math.FusedMultiplyAdd((radius - CylinderRadius) / _scale, rho + cylinder, offset * offset) / (2 * rho);
            var cuts = new List<CircleCut>();
            AddCircularRoots(cuts, projection, _toTorus.Origin.X / _scale, _toTorus.Origin.Y / _scale);
            foreach (var cut in cuts)
                RegisterStation(cut.Angle, tube, turn);
        }

        private void AddParallelCylinderTurns()
        {
            AddTorusLatitude(NormalizeSectionAngle(-_phase), true);
            AddTorusLatitude(NormalizeSectionAngle(Math.PI - _phase), true);
            var cuts = new List<CircleCut>();
            AddCircularRoots(cuts, CylinderRadius, _toTorus.Origin.Y, -_toTorus.Origin.X, true);
            AddCircularRoots(cuts, -CylinderRadius, _toTorus.Origin.Y, -_toTorus.Origin.X, true);
            foreach (var cut in cuts)
                if (cut.Angle <= _sweep + AngularRoundoff)
                    _cuts.Add(cut);
        }

        private double[] ParallelTubeAngles(double sweep)
        {
            var (s, c) = Math.SinCos(sweep - CylinderAzimuth);
            var radius = CylinderRadius;
            var distance = CylinderOffset;
            var projection = distance * c;
            var across = Math.Abs(distance * s);
            if (across - radius > AngularRoundoff * (distance + radius))
                return [];
            var reach = across < radius ? CircularLineIntersection.HalfChordLength(radius, across) : 0;
            var loss = -(across / radius) * (across / (1 + reach / radius));
            var cuts = new List<CircleCut>();
            Add(1);
            Add(-1);
            return SortCircleCuts(cuts).Select(cut => cut.Angle).ToArray();

            void Add(int sign)
            {
                var inner = _major - _minor;
                var outer = _major + _minor;
                var innerGap = sign * radius - inner;
                var outerGap = outer - sign * radius;
                var a = Math.FusedMultiplyAdd(sign, loss, projection + innerGap);
                var b = Math.FusedMultiplyAdd(-sign, loss, outerGap - projection);
                var roundoff = AngularRoundoff * (distance + Math.Abs(loss));
                if (a < -roundoff - AngularRoundoff * Math.Abs(innerGap) ||
                    b < -roundoff - AngularRoundoff * Math.Abs(outerGap))
                    return;
                var angle = 2 * Math.Atan2(Math.Sqrt(Math.Max(0, b)), Math.Sqrt(Math.Max(0, a)));
                cuts.Add(new(NormalizeSectionAngle(angle - _phase), false));
                cuts.Add(new(NormalizeSectionAngle(-angle - _phase), false));
            }
        }
    }
}
