namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private sealed partial class SphereTorusSection
    {
        private void AddSphereCuts()
        {
            var angles = _sphere.Angles;
            AddMeridian(0, _boundaries, true);
            if (angles.Width < Math.Tau)
                AddMeridian(angles.Width, _boundaries, false);
            AddLatitude(angles.Min.Y, _boundaries);
            AddLatitude(angles.Max.Y, _boundaries);
            for (var u = ConicSplineForm.QuarterTurn; u < angles.Width; u += ConicSplineForm.QuarterTurn)
                AddMeridian(u, _knots, false);
            if (angles.Min.Y < 0 && angles.Max.Y > 0)
                AddLatitude(0, _knots);
        }

        private void AddMeridian(double angle, List<TorusBranchCut> cuts, bool seam)
        {
            var (s, c) = Math.SinCos(angle);
            var direction = _sphere.Frame.XAxis.Scale(c).Add(_sphere.Frame.YAxis.Scale(s));
            AddSphereCircle(_center.OffsetFrom(default).Divide(_scale),
                _frame.ToLocal(direction).Scale(_sphereRadius / _scale),
                _frame.ToLocal(_sphere.Frame.ZAxis).Scale(_sphereRadius / _scale), cuts, seam, true);
        }

        private void AddLatitude(double angle, List<TorusBranchCut> cuts)
        {
            var (s, c) = Math.SinCos(angle);
            var sphereRadius = _sphereRadius / _scale;
            var center = _center.OffsetFrom(default).Divide(_scale)
                .Add(_frame.ToLocal(_sphere.Frame.ZAxis).Scale(sphereRadius * s));
            if (Math.Abs(angle) >= Math.PI / 2 - AngularRoundoff)
            {
                AddSphereEvent(center, cuts, true, Math.Sign(angle));
                return;
            }
            AddSphereCircle(center, _frame.ToLocal(_sphere.Frame.XAxis).Scale(sphereRadius * c),
                _frame.ToLocal(_sphere.Frame.YAxis).Scale(sphereRadius * c), cuts, false, false);
        }

        private void AddSphereCircle(Vector3d center, Vector3d x, Vector3d y,
            List<TorusBranchCut> cuts, bool seam, bool half)
        {
            foreach (var root in TorusCircleAngles(center, x, y, Big, Small))
            {
                var (s, c) = Math.SinCos(root);
                if (!half || c > AngularRoundoff)
                    AddSphereEvent(center.Add(x.Scale(c)).Add(y.Scale(s)), cuts, seam, 0);
            }
        }

        private void AddSphereEvent(Vector3d point, List<TorusBranchCut> cuts, bool seam, int pole)
        {
            var radius = double.Hypot(point.X, point.Y);
            if (radius <= _roundoff / _scale)
                return;
            Register(1);
            if (_major < _minor)
                Register(-1);

            void Register(int sign)
            {
                var x = Math.FusedMultiplyAdd(sign, radius, -Big);
                if (Math.Abs(double.Hypot(x, point.Z) - Small) > 64 * AngularRoundoff)
                    return;
                var sweep = NormalizeSectionAngle(Math.Atan2(sign * point.Y, sign * point.X));
                var tube = NormalizeSectionAngle(Math.Atan2(point.Z, x) - _phase);
                if (sweep <= _sweep + AngularRoundoff && tube <= _tube + AngularRoundoff)
                    RegisterCut(sweep, tube, cuts, seam, pole);
            }
        }
    }
}
