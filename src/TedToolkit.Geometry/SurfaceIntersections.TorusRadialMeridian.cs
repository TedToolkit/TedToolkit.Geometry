namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private sealed partial class TorusRadialSection
    {
        private double _sharedMeridian = double.NaN;
        private double _meridianSlope;

        private bool AddSharedMeridian()
        {
            if (Math.Abs(_toTorus.Z.Z) * _minor > _roundoff)
                return false;
            var azimuth = Math.Atan2(_toTorus.Z.Y, _toTorus.Z.X);
            if (!TryAdd(azimuth + Math.PI / 2) && !TryAdd(azimuth - Math.PI / 2))
                return false;
            _cuts.Add(new(_sharedMeridian, false));
            AddTorusLatitude(NormalizeSectionAngle(-_phase), true);
            AddTorusLatitude(NormalizeSectionAngle(Math.PI - _phase), true);
            foreach (var pole in _poleTubes)
            {
                var cosine = Math.Cos(pole + _phase);
                var cuts = new List<CircleCut>();
                AddCircularRoots(cuts, cosine, cosine, -_meridianSlope);
                foreach (var cut in cuts)
                    RegisterStation(NormalizeSectionAngle(cut.Angle + _sharedMeridian), pole, true);
            }
            return true;

            bool TryAdd(double a)
            {
                var angle = NormalizeSectionAngle(a);
                var (sine, cosine) = PlanarConic.SinCos(angle);
                var center = _toRadial.Point(new(_major * cosine, _major * sine, 0));
                if (double.Hypot(center.X, center.Y) > _roundoff ||
                    Math.Abs(_radial.Radius(center.Z) - _minor) > _roundoff)
                    return false;
                var orientation = Math.Sign(Math.FusedMultiplyAdd(-sine, _toTorus.Z.X, cosine * _toTorus.Z.Y));
                _sharedMeridian = angle;
                _meridianSlope = orientation * _radial.Slope;
                if (angle <= _sweep + AngularRoundoff && SectionContains(_radial.Heights, center.Z))
                {
                    var (s, c) = PlanarConic.SinCos(_phase);
                    var radial = _toRadial.Direction(new(cosine, sine, 0));
                    var start = radial.Scale(c).Add(_toRadial.Z.Scale(s));
                    AddAlignedCircle(angle, _radial.Heights.Clamp(center.Z), -orientation,
                        Math.Atan2(start.Y, start.X), _radial.Slope == 0, false);
                }
                return true;
            }
        }

        private double[] SharedMeridianTubeAngles(double sweep)
        {
            var angles = _poleTubes.Select(pole => new CircleCut(pole, false)).ToList();
            var relative = Math.IEEERemainder(sweep - _sharedMeridian, Math.Tau);
            var (s, c) = Math.SinCos(relative / 2);
            // Cancel the signed radius and the small angular factor of the
            // implicit equation at the common meridian.
            var cosine = _meridianSlope == 0 ? (Major / Minor) * (s / c) * (s / c) :
                ReadConeRoot(s, c);
            if (Math.Abs(cosine) <= 1 + AngularRoundoff)
            {
                var angle = Math.Acos(Math.Clamp(cosine, -1, 1));
                angles.Add(new(NormalizeSectionAngle(angle - _phase), false));
                angles.Add(new(NormalizeSectionAngle(-angle - _phase), false));
            }
            return SortCircleCuts(angles).Select(cut => cut.Angle).ToArray();

            double ReadConeRoot(double sine, double cosine)
            {
                var axis = _meridianSlope * cosine;
                var square = (sine - axis) * (sine + axis);
                var a = Minor * sine * (square - 1);
                var b = Math.FusedMultiplyAdd(-Major * sine, square, Minor * axis);
                return a == 0 ? double.NaN : b / a;
            }
        }
    }
}
