// Follows the bounded intersection contract of SolidCore's surface/surface/p2.rs
// and the torus residual in surface/implicit.rs.
namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    /// <summary>Intersects two bounded ring tori.</summary>
    /// <param name="first">The first torus.</param>
    /// <param name="firstDomain">Its sweep and tube angle intervals in radians, each of at most one turn.</param>
    /// <param name="second">The second torus.</param>
    /// <param name="secondDomain">Its sweep and tube angle intervals in radians, each of at most one turn.</param>
    /// <param name="tolerance">The finite positive model-space bound for both chart lifts.</param>
    /// <returns>Clipped spatial curves, isolated contacts, and common regions with their rational charts.</returns>
    /// <exception cref="ArgumentNullException">Either torus is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">Either angle domain or the tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">A section or its lift cannot be resolved within tolerance.</exception>
    public static RadialSurfaceIntersection IntersectTori(TorusSurface3d first, Bounds2d firstDomain,
        TorusSurface3d second, Bounds2d secondDomain, double tolerance = 1e-6)
    {
        ArgumentNullException.ThrowIfNull(first);
        ArgumentNullException.ThrowIfNull(second);
        return IntersectTori(new TorusFaceLabel(first.Frame, first.MajorRadius, first.MinorRadius, first.TubeStartRadians), firstDomain,
            new TorusFaceLabel(second.Frame, second.MajorRadius, second.MinorRadius, second.TubeStartRadians), secondDomain, tolerance);
    }

    /// <summary>Intersects two bounded ring, horn, or spindle tori.</summary>
    /// <param name="first">The first torus face label with positive radii.</param>
    /// <param name="firstDomain">Its sweep and tube angle intervals in radians, each of at most one turn.</param>
    /// <param name="second">The second torus face label with positive radii.</param>
    /// <param name="secondDomain">Its sweep and tube angle intervals in radians, each of at most one turn.</param>
    /// <param name="tolerance">The finite positive model-space bound for both chart lifts.</param>
    /// <returns>Clipped spatial curves, isolated contacts, and common regions with their rational charts.</returns>
    /// <exception cref="ArgumentNullException">Either torus is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">Either torus, angle domain, or the tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">A section or its lift cannot be resolved within tolerance.</exception>
    public static RadialSurfaceIntersection IntersectTori(TorusFaceLabel first, Bounds2d firstDomain,
        TorusFaceLabel second, Bounds2d secondDomain, double tolerance = 1e-6)
    {
        ValidateSectionTolerance(tolerance);
        var a = new TorusSectionChart(first, firstDomain, nameof(first), nameof(firstDomain));
        var b = new TorusSectionChart(second, secondDomain, nameof(second), nameof(secondDomain));
        if (a.Frame.ZAxis.Cross(b.Frame.ZAxis).Length <= AngularRoundoff)
            return IntersectParallelTori(a, b, tolerance);
        if (a.Frame.Origin == b.Frame.Origin && a.Major == b.Major && a.Minor == b.Minor)
            return new CenteredTorusSection(a, b, tolerance).Intersect();
        return new TorusPairSection(a, b, tolerance).Intersect();
    }

    private sealed partial class TorusPairSection
    {
        private readonly TorusSectionChart _first;
        private readonly TorusSectionChart _second;
        private readonly RadialFrameMap _toSecond;
        private readonly RadialFrameMap _toFirst;
        private readonly double _a;
        private readonly double _r;
        private readonly double _b;
        private readonly double _s;
        private readonly double _scale;
        private readonly double _tolerance;
        private readonly double _roundoff;
        private readonly Vector3d _offset;
        private readonly List<RadialSurfaceIntersectionCurve> _curves = [];
        private readonly List<SurfaceIntersectionSample> _points = [];
        private readonly List<CircleCut> _cuts = [];
        private readonly List<Point2d> _stations = [];
        private readonly double[] _firstPoles;
        private readonly double[] _sharedPoles;

        public TorusPairSection(TorusSectionChart first, TorusSectionChart second, double tolerance)
        {
            _first = first;
            _second = second;
            _tolerance = tolerance;
            _toSecond = new(first.Frame, second.Frame);
            _toFirst = new(second.Frame, first.Frame);
            _scale = Math.Max(Math.Max(Math.Max(first.Major, first.Minor), Math.Max(second.Major, second.Minor)),
                _toSecond.Origin.MaximumMagnitude);
            if (!_toSecond.Origin.IsFinite || !_toFirst.Origin.IsFinite || !double.IsFinite(_scale))
                throw new ArithmeticException("The relative torus frames cannot be represented.");
            _a = first.Major / _scale;
            _r = first.Minor / _scale;
            _b = second.Major / _scale;
            _s = second.Minor / _scale;
            _offset = _toSecond.Origin.Divide(_scale);
            _roundoff = Math.Min(tolerance / _scale / 64, 64 * AngularRoundoff);
            _firstPoles = PoleTubes(first, _a, _r);
            _sharedPoles = _firstPoles.Where(tube =>
            {
                var point = SecondPoint(0, tube);
                return SecondGap(point, SecondSheet(point)) <= _roundoff;
            }).ToArray();
        }

        public RadialSurfaceIntersection Intersect()
        {
            var displacement = _second.Frame.Origin.OffsetFrom(_first.Frame.Origin);
            var gap = (displacement.Length - (_first.Major + _first.Minor)) - (_second.Major + _second.Minor);
            if (gap < 0 && !ResolveBore(true) && !ResolveBore(false))
            {
                FindCommonMeridians();
                AddTurns();
                AddDomainCuts();
                AddCommonMeridians();
                TraceSections();
            }
            else if (gap == 0 && displacement.TryNormalizeDirection(out var direction))
            {
                // The bounding spheres share just one point. Each torus can
                // reach it only along its outer equator.
                AddEquatorialContact(direction, direction.Scale(-1), 0, 0);
            }
            var merge = 8 * _roundoff * _scale;
            return new(_first.Form, _second.Form, false, _curves.ToArray(), _points.Where(sample =>
                !_curves.Any(curve => curve.Curve.ControlPoints[0].OffsetFrom(sample.Point).Length <= merge ||
                    curve.Curve.ControlPoints[^1].OffsetFrom(sample.Point).Length <= merge)).ToArray(), []);
        }

        private bool ResolveBore(bool firstContains)
        {
            var ring = firstContains ? _first : _second;
            var inner = firstContains ? _second : _first;
            if (ring.Major <= ring.Minor)
                return false;
            var center = (firstContains ? _toFirst : _toSecond).Origin;
            var radial = double.Hypot(center.X, center.Y);
            var margin = (ring.Major - ring.Minor - radial) - (inner.Major + inner.Minor);
            if (margin < 0)
                return false;
            if (margin > 0 || Math.Abs(center.Z) > _roundoff * _scale)
                return true;

            // Equality confines the contact to the inner and outer equators.
            // Concentric equators meet in the two directions shared by their planes.
            if (radial > 0)
                Add(ring.Frame.ToWorld(new Vector3d(center.X / radial, center.Y / radial, 0)));
            else if (ring.Frame.ZAxis.Cross(inner.Frame.ZAxis).TryNormalizeDirection(out var line))
            {
                Add(line);
                Add(line.Scale(-1));
            }
            return true;

            void Add(Vector3d direction) =>
                AddEquatorialContact(direction, direction, firstContains ? Math.PI : 0, firstContains ? 0 : Math.PI);
        }

        private void AddEquatorialContact(Vector3d firstDirection, Vector3d secondDirection, double firstTube, double secondTube)
        {
            var a = _first.Frame.ToLocal(firstDirection);
            var b = _second.Frame.ToLocal(secondDirection);
            if (Math.Abs(a.Z) > AngularRoundoff || Math.Abs(b.Z) > AngularRoundoff)
                return;
            var uv = new Point2d(NormalizeSectionAngle(Math.Atan2(a.Y, a.X)), NormalizeSectionAngle(firstTube - _first.Phase));
            var xy = new Point2d(NormalizeSectionAngle(Math.Atan2(b.Y, b.X)), NormalizeSectionAngle(secondTube - _second.Phase));
            if (uv.X <= _first.Sweep + AngularRoundoff && uv.Y <= _first.Tube + AngularRoundoff && InsideSecond(xy))
                AddPoint(uv, xy);
        }

        private void AddTurns()
        {
            // In the second frame the squared norm of a circular meridian point is
            // harmonic. Its tube cosine contributes a constant plus a sweep term.
            var center = new Vector3d(2 * _b * _offset.X, 2 * _b * _offset.Y,
                _offset.LengthSquared + _a * _a + _r * _r + (_b - _s) * (_b + _s));
            AddCircularFamilyTurns(_cuts, _first.Sweep, center, Encode(_toSecond.Z), Encode(_toSecond.X), Encode(_toSecond.Y),
                _a, _r, 2 * _a * _r, _meridians.Count == 0 && _sharedPoles.Length == 0 ? null : RemoveSingularFactors);

            Vector3d Encode(Vector3d direction) => new(2 * _b * direction.X, 2 * _b * direction.Y, 2 * _offset.Dot(direction));
        }

        private static Vector3d Across(Vector3d x, Vector3d y, double angle)
        {
            var (s, c) = PlanarConic.SinCos(angle);
            return x.Scale(c).Add(y.Scale(s));
        }

        private Vector3d SecondPoint(double u, double v)
        {
            var (sin, cos) = PlanarConic.SinCos(v + _first.Phase);
            return _offset.Add(Across(_toSecond.X, _toSecond.Y, u).Scale(Math.FusedMultiplyAdd(_r, cos, _a)))
                .Add(_toSecond.Z.Scale(_r * sin));
        }

        private double SecondGap(Vector3d p, int sheet)
        {
            var d = double.Hypot(p.X, p.Y);
            return Math.Abs(double.Hypot(Math.FusedMultiplyAdd(sheet, d, -_b), p.Z) - _s);
        }

        private Point2d SecondAngles(Vector3d point, int sheet)
        {
            var r = double.Hypot(point.X, point.Y);
            return new(NormalizeSectionAngle(Math.Atan2(sheet * point.Y, sheet * point.X)),
                NormalizeSectionAngle(Math.Atan2(point.Z, Math.FusedMultiplyAdd(sheet, r, -_b)) - _second.Phase));
        }

        private int SecondSheet(Vector3d point) => _b < _s && SecondGap(point, -1) < SecondGap(point, 1) ? -1 : 1;

        private bool InsideSecond(Point2d uv) =>
            uv.X <= _second.Sweep + AngularRoundoff && uv.Y <= _second.Tube + AngularRoundoff;

        private void AddPoint(Point2d firstAngles, Point2d secondAngles)
        {
            var a = _first.Coordinates(firstAngles.X, firstAngles.Y);
            var b = _second.Coordinates(secondAngles.X, secondAngles.Y);
            var point = _first.Form.Spline.Evaluate(a.X, a.Y);
            if (_points.Any(sample => sample.Point.OffsetFrom(point).Length <= 8 * _roundoff * _scale))
                return;
            if (_second.Form.Spline.Evaluate(b.X, b.Y).OffsetFrom(point).Length > _tolerance)
                throw new ArithmeticException("A torus point contact cannot be lifted within tolerance.");
            _points.Add(new(point, a, b));
        }

        private static double[] PoleTubes(TorusSectionChart chart, double major, double minor)
        {
            if (major > minor)
                return [];
            var z = CircularLineIntersection.HalfChordLength(minor, major);
            return z == 0 ? [NormalizeSectionAngle(Math.PI - chart.Phase)] :
                [NormalizeSectionAngle(Math.Atan2(z, -major) - chart.Phase),
                    NormalizeSectionAngle(Math.Atan2(-z, -major) - chart.Phase)];
        }

        private static double AngleDistance(double a, double b) => Math.Abs(Math.IEEERemainder(a - b, Math.Tau));

        private static double Around(double angle, double near) => angle + Math.Round((near - angle) / Math.Tau) * Math.Tau;
    }
}
