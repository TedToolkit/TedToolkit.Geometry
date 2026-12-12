namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private sealed partial class SphereTorusSection
    {
        private double Big => _major / _scale;
        private double Small => _minor / _scale;
        private double Level => _center.Z / _scale;

        private double MeridianDifference
        {
            get
            {
                var offset = _offset / _scale;
                var radius = _sphereRadius / _scale;
                return Math.FusedMultiplyAdd(Level, Level, (offset - Big) * (offset + Big) +
                    (Small - radius) * (Small + radius));
            }
        }

        private void AddCoaxialRings()
        {
            if (!TryTube(Big, -1, false, out var first, out _) || !TryTube(Big, 1, false, out var second, out _))
                return;

            // surf_of_revolution/p3.rs::intersect_revolved_into pairs the two
            // generators when the axes are parallel. The first coplanar circle
            // solution is on the center-to-center vector crossed with the
            // torus generator's normal (geom_utility/p1.rs).
            var axesAngle = _frame.ZAxis.AngleTo(_sphere.Frame.ZAxis);
            var pairedGenerators = Math.Min(axesAngle, Math.PI - axesAngle) < 1e-4 * (Math.PI / 180);
            if (pairedGenerators)
                (first, second) = (second, first);

            var tangent = SameTorusAngle(first, second);
            AddRing(first, tangent, pairedGenerators);
            if (!tangent)
                AddRing(second, false, pairedGenerators);
        }

        private void AddRing(double angle, bool tangent, bool pairedGenerators)
        {
            var tube = NormalizeSectionAngle(angle);
            if (tube > _tube + AngularRoundoff)
                return;
            var (s, c) = PlanarConic.SinCos(tube + _phase);
            var radius = Math.FusedMultiplyAdd(_minor, c, _major);
            // The sphere's generator is its pole-to-pole meridian in this
            // half-plane (sphere.rs::Sphere::new). A negative spindle radius
            // lies beyond the axis and cannot meet that meridian.
            if (pairedGenerators && radius < -_roundoff)
                return;
            if (Math.Abs(radius) <= _roundoff)
            {
                AddPoint(0, tube);
                return;
            }
            var center = _frame.Origin.Along(_frame.ZAxis, _minor * s);
            var sign = Math.Sign(radius);
            AddCircle(center, _frame.XAxis.Scale(sign), _frame.YAxis.Scale(sign), Math.Abs(radius), true, tube, tangent);
        }

        private bool TryCommonMeridians()
        {
            var radiusDifference = (Small - Big) * (Small + Big);
            var offset = _offset / _scale;
            var sphere = _sphereRadius / _scale;
            var sphereDifference = (offset - sphere) * (offset + sphere);
            var roundoff = AngularRoundoff * (Math.Abs(radiusDifference) + Math.Abs(sphereDifference));
            if (Math.Abs(_center.Z) > _roundoff || Math.Abs(radiusDifference + sphereDifference) > roundoff)
                return false;
            // At this station the equation factors into a sweep condition and
            // the signed radial coordinate of the torus.
            var cuts = new List<CircleCut>();
            AddCircularRoots(cuts, Big, _center.X / _scale, _center.Y / _scale);
            var (sinPhase, cosPhase) = PlanarConic.SinCos(_phase);
            foreach (var cut in SortCircleCuts(cuts))
            {
                if (cut.Angle > _sweep + AngularRoundoff)
                    continue;
                var (sin, cos) = PlanarConic.SinCos(cut.Angle);
                var radial = _frame.ToWorld(new Vector3d(cos, sin, 0));
                var center = _frame.Origin.Along(radial, _major);
                var x = radial.Scale(cosPhase).Add(_frame.ZAxis.Scale(sinPhase));
                var y = radial.Scale(-sinPhase).Add(_frame.ZAxis.Scale(cosPhase));
                var axisContact = Math.Abs(_offset - _major) <= _roundoff;
                AddCircle(center, x, y, _minor, false, cut.Angle, axisContact);
            }
            return true;
        }

        private void AddCircle(Point3d center, Vector3d x, Vector3d y, double radius,
            bool varySweep, double fixedAngle, bool tangent)
        {
            if (!Frame3d.TryCreate(center, x, y, out var frame))
                throw new ArithmeticException("A sphere and torus section circle cannot be represented.");
            var circle = new Circle3d(frame, radius);
            var width = varySweep ? _sweep : _tube;
            var cuts = new List<CircleCut> { new(0, true) };
            if (width < Math.Tau)
                cuts.Add(new(width, false));
            if (!varySweep)
                foreach (var pole in _sharedPoles)
                    if (pole <= width + AngularRoundoff)
                        cuts.Add(new(pole, true));
            _sphere.AddBoundaryCuts(circle, cuts);
            SnapRadialCuts(cuts, width);
            var clipped = ClipCircle(circle, cuts, point =>
                CircleAngle(circle, point) <= width + AngularRoundoff && _sphere.Contains(point));
            var fixedParameter = ToTorusParameter(fixedAngle, !varySweep);
            foreach (var part in clipped.Arcs)
            {
                var range = new ParameterInterval(ToTorusParameter(part.Min, varySweep), ToTorusParameter(part.Max, varySweep));
                if (!(range.Length > 0))
                    throw new ArithmeticException("A circle interval collapses in the torus chart.");
                var leader = varySweep ? _torus.Spline.CreateIsoCurveAtV(fixedParameter, range) :
                    _torus.Spline.CreateIsoCurveAtU(fixedParameter, range);
                var sphereTrim = FitCircularSection(circle, part, _sphere, null, _tolerance,
                    span => leader.Extract(new(ToTorusParameter(span.Min, varySweep), ToTorusParameter(span.Max, varySweep))));
                var a = varySweep ? new Point3d(range.Min, fixedParameter, 0) : new(fixedParameter, range.Min, 0);
                var b = varySweep ? new Point3d(range.Max, fixedParameter, 0) : new(fixedParameter, range.Max, 0);
                var trim = new BSplineCurve(1, [a, b], [range.Min, range.Min, range.Max, range.Max]);
                _curves.Add(new(leader, sphereTrim.FirstParameters, trim, sphereTrim.Bound, 0, tangent));
            }
            foreach (var point in clipped.Points)
            {
                var angle = CircleAngle(circle, point);
                AddPoint(varySweep ? angle : fixedAngle, varySweep ? fixedAngle : angle);
            }
        }

        private void AddSharedPoles()
        {
            if (_major > _minor)
                return;
            var h = _major < _minor ? CircularLineIntersection.HalfChordLength(_minor, _major) : 0;
            Add(h);
            if (h != 0)
                Add(-h);

            void Add(double height)
            {
                if (Math.Abs(double.Hypot(_offset, height - _center.Z) - _sphereRadius) > _roundoff)
                    return;
                var tube = NormalizeSectionAngle(Math.Atan2(height, -_major) - _phase);
                _sharedPoles.Add(tube);
                if (tube <= _tube + AngularRoundoff)
                    AddPoint(0, tube);
            }
        }

        private bool TrySupportingContact()
        {
            var near = double.Hypot(_major - _offset, _center.Z);
            var far = double.Hypot(_major + _offset, _center.Z);
            var minimum = Math.Max(0, Math.Max(near - _minor, _minor - far));
            var maximum = far + _minor;
            if (minimum - _sphereRadius > _roundoff || _sphereRadius - maximum > _roundoff)
                return true;
            var outer = _sphereRadius == maximum;
            var inner = _sphereRadius == minimum;
            if (!outer && !inner)
                return false;

            var nearestSweep = inner && near > _minor;
            var sweep = NormalizeSectionAngle(Math.Atan2(_center.Y, _center.X) + (nearestSweep ? 0 : Math.PI));
            var toward = Math.Atan2(_center.Z, (nearestSweep ? _offset : -_offset) - _major);
            var tube = NormalizeSectionAngle(toward + (outer ? Math.PI : 0) - _phase);
            if (sweep <= _sweep + AngularRoundoff && tube <= _tube + AngularRoundoff)
                AddPoint(sweep, tube);
            return true;
        }
    }

    private static bool SameTorusAngle(double a, double b) =>
        Math.Abs(Math.IEEERemainder(a - b, Math.Tau)) <= 4 * AngularRoundoff;
}
