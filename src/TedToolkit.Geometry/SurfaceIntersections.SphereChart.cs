namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private sealed partial class SphereSectionChart
    {
        private readonly Frame3d _frame;
        private readonly double _radius;
        private readonly double _pointRoundoff;
        private readonly Bounds2d _angles;
        private readonly bool _wholeTurn;

        public SphereSectionChart(SphereSurface3d sphere, Bounds2d domain)
        {
            var (sine, cosine) = Math.SinCos(domain.U.Min);
            var axis = sphere.Frame.XAxis.Scale(cosine).Add(sphere.Frame.YAxis.Scale(sine));
            if (!Frame3d.TryCreateFromStep(sphere.Frame.Origin, sphere.Frame.ZAxis, axis, out _frame))
                throw new ArithmeticException("The sphere's longitude frame cannot be represented.");
            _radius = sphere.Radius;
            _pointRoundoff = AngularRoundoff * _radius;
            _wholeTurn = domain.Width >= Math.Tau - AngularRoundoff;
            _angles = new(new ParameterInterval(0, _wholeTurn ? Math.Tau : domain.Width), domain.V);
            Form = SurfaceSplineForm.Create(new SphereFaceLabel(_frame, _radius), _angles);
        }

        public SurfaceSplineForm Form { get; }
        public Frame3d Frame => _frame;
        public Bounds2d Angles => _angles;

        public void AddBoundaryCuts(Circle3d circle, List<CircleCut> cuts)
        {
            AddMeridian(circle, cuts, 0, _wholeTurn);
            if (!_wholeTurn)
                AddMeridian(circle, cuts, _angles.U.Max, false);
            AddLatitude(circle, cuts, _angles.V.Min);
            AddLatitude(circle, cuts, _angles.V.Max);
            AddPole(circle, cuts, -_radius);
            AddPole(circle, cuts, _radius);
        }

        public void AddPatchCuts(Circle3d circle, List<CircleCut> cuts)
        {
            for (var longitude = Math.PI / 2; longitude < _angles.U.Max; longitude += Math.PI / 2)
                AddMeridian(circle, cuts, longitude, seam: false);
            if (_angles.V.Min < 0 && _angles.V.Max > 0)
                AddLatitude(circle, cuts, 0);
        }

        public bool Contains(Point3d point)
        {
            var uv = ReadAngles(point, _angles.U.Midpoint);
            return (_wholeTurn || ContainsAngle(_angles.U, uv.X)) && ContainsAngle(_angles.V, uv.Y);

            static bool ContainsAngle(ParameterInterval interval, double angle) =>
                angle >= interval.Min - AngularRoundoff && angle <= interval.Max + AngularRoundoff;
        }

        public Point2d Coordinates(Point3d point) =>
            Form.ToSplineParameters(_angles.Clamp(ReadAngles(point, _angles.U.Midpoint)));

        public Point2d TraceCoordinates(Point3d point, double near, Vector3d inward, int pole)
        {
            var angles = pole == 0 ? ReadAngles(point, near, inward) :
                new Point2d(Longitude(_frame.ToLocal(inward), near), pole * Math.PI / 2);
            var uv = Form.ToSplineParameters(_angles.Clamp(angles));
            return new(Snap(uv.X), Snap(uv.Y));

            static double Snap(double value)
            {
                var integer = Math.Round(value);
                return Math.Abs(value - integer) <= 64 * AngularRoundoff ? integer : value;
            }
        }

        public double NearbyLongitude(Point3d point) => _angles.U.Clamp(ReadAngles(point, _angles.U.Midpoint).X);

        private void AddMeridian(Circle3d circle, List<CircleCut> cuts, double angle, bool seam)
        {
            var (sine, cosine) = Math.SinCos(angle);
            var outward = _frame.XAxis.Scale(cosine).Add(_frame.YAxis.Scale(sine));
            var normal = _frame.ZAxis.Cross(outward);
            AddCircleCuts(cuts, circle, new(_frame.Origin, normal), _pointRoundoff, seam,
                point => point.OffsetFrom(_frame.Origin).Dot(outward) > _pointRoundoff);
        }

        private void AddLatitude(Circle3d circle, List<CircleCut> cuts, double angle) =>
            AddCircleCuts(cuts, circle, new(_frame.Origin.Along(_frame.ZAxis, _radius * Math.Sin(angle)), _frame.ZAxis), _pointRoundoff);

        private void AddPole(Circle3d circle, List<CircleCut> cuts, double height)
        {
            var pole = _frame.Origin.Along(_frame.ZAxis, height);
            var local = circle.Frame.ToLocal(pole);
            if (Math.Abs(local.Z) <= _pointRoundoff &&
                Math.Abs(double.Hypot(local.X, local.Y) - circle.Radius) <= _pointRoundoff)
                cuts.Add(new(CircleAngle(circle, pole), true));
        }

        private Point2d ReadAngles(Point3d point, double near, Vector3d directionAtPole = default)
        {
            var local = _frame.ToLocal(point);
            var radial = double.Hypot(local.X, local.Y);
            var axis = radial <= _pointRoundoff ? _frame.ToLocal(directionAtPole) : local.OffsetFrom(default);
            return new(Longitude(axis, near), Math.Atan2(local.Z, radial));
        }

        private static double Longitude(Vector3d direction, double near)
        {
            var longitude = direction.X == 0 && direction.Y == 0 ? near : Math.Atan2(direction.Y, direction.X);
            return longitude + Math.Round((near - longitude) / Math.Tau) * Math.Tau;
        }
    }
}
