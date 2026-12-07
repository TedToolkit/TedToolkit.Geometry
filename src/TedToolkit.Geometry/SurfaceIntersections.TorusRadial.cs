// Follows the bounded intersection contract of SolidCore's surface/surface/p2.rs.

namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    /// <summary>Intersects a bounded ring torus and a bounded cylinder.</summary>
    /// <param name="torus">The torus, including its sweep frame and tube phase.</param>
    /// <param name="torusDomain">The sweep and tube angle intervals in radians.</param>
    /// <param name="cylinder">The cylinder.</param>
    /// <param name="cylinderDomain">The angular interval in radians and finite height interval.</param>
    /// <param name="tolerance">The finite positive limit for both chart lifts.</param>
    /// <returns>Clipped curves and isolated contacts, with torus parameters first.</returns>
    public static RadialSurfaceIntersection IntersectTorusCylinder(TorusSurface3d torus, Bounds2d torusDomain,
        CylinderSurface3d cylinder, Bounds2d cylinderDomain, double tolerance = 1e-6)
    {
        ArgumentNullException.ThrowIfNull(torus);
        return IntersectTorusCylinder(new TorusFaceLabel(torus.Frame, torus.MajorRadius, torus.MinorRadius, torus.TubeStartRadians),
            torusDomain, cylinder, cylinderDomain, tolerance);
    }

    /// <summary>Intersects a bounded ring, horn, or spindle torus and a bounded cylinder.</summary>
    /// <param name="torus">The torus face label, including its sweep frame and tube phase.</param>
    /// <param name="torusDomain">The sweep and tube angle intervals in radians.</param>
    /// <param name="cylinder">The cylinder.</param>
    /// <param name="cylinderDomain">The angular interval in radians and finite height interval.</param>
    /// <param name="tolerance">The finite positive limit for both chart lifts.</param>
    /// <returns>Clipped curves and isolated contacts, with torus parameters first.</returns>
    /// <exception cref="ArgumentException">A surface, radius, domain, or tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">An intersection cannot be represented within tolerance.</exception>
    public static RadialSurfaceIntersection IntersectTorusCylinder(TorusFaceLabel torus, Bounds2d torusDomain,
        CylinderSurface3d cylinder, Bounds2d cylinderDomain, double tolerance = 1e-6)
    {
        ArgumentNullException.ThrowIfNull(cylinder);
        ValidateSectionTolerance(tolerance);
        return new TorusRadialSection(torus, torusDomain,
            new PairChart(cylinder.Frame, cylinder.Radius, 0, cylinderDomain, nameof(cylinderDomain)), tolerance).Intersect();
    }

    /// <summary>Intersects a bounded ring torus and a bounded cone nappe.</summary>
    /// <param name="torus">The torus, including its sweep frame and tube phase.</param>
    /// <param name="torusDomain">The sweep and tube angle intervals in radians.</param>
    /// <param name="cone">The cone with nonnegative radii on its height interval.</param>
    /// <param name="coneDomain">The angular interval in radians and finite height interval.</param>
    /// <param name="tolerance">The finite positive limit for both chart lifts.</param>
    /// <returns>Clipped curves and isolated contacts, with torus parameters first.</returns>
    public static RadialSurfaceIntersection IntersectTorusCone(TorusSurface3d torus, Bounds2d torusDomain,
        ConeSurface3d cone, Bounds2d coneDomain, double tolerance = 1e-6)
    {
        ArgumentNullException.ThrowIfNull(torus);
        return IntersectTorusCone(new TorusFaceLabel(torus.Frame, torus.MajorRadius, torus.MinorRadius, torus.TubeStartRadians),
            torusDomain, cone, coneDomain, tolerance);
    }

    /// <summary>Intersects a bounded ring, horn, or spindle torus and a bounded cone nappe.</summary>
    /// <param name="torus">The torus face label, including its sweep frame and tube phase.</param>
    /// <param name="torusDomain">The sweep and tube angle intervals in radians.</param>
    /// <param name="cone">The cone with nonnegative radii on its height interval.</param>
    /// <param name="coneDomain">The angular interval in radians and finite height interval.</param>
    /// <param name="tolerance">The finite positive limit for both chart lifts.</param>
    /// <returns>Clipped curves and isolated contacts, with torus parameters first.</returns>
    /// <exception cref="ArgumentException">A surface, radius, domain, or tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">An intersection cannot be represented within tolerance.</exception>
    public static RadialSurfaceIntersection IntersectTorusCone(TorusFaceLabel torus, Bounds2d torusDomain,
        ConeSurface3d cone, Bounds2d coneDomain, double tolerance = 1e-6)
    {
        ArgumentNullException.ThrowIfNull(cone);
        ValidateSectionTolerance(tolerance);
        return new TorusRadialSection(torus, torusDomain,
            new PairChart(cone.Frame, cone.RadiusAtOrigin, cone.HalfAngleRadians, coneDomain, nameof(coneDomain)), tolerance).Intersect();
    }

    private sealed partial class TorusRadialSection
    {
        private readonly Frame3d _frame;
        private readonly PairChart _radial;
        private readonly SurfaceSplineForm _torus;
        private readonly RadialFrameMap _toRadial;
        private readonly RadialFrameMap _toTorus;
        private readonly double _major;
        private readonly double _minor;
        private readonly double _phase;
        private readonly double _sweep;
        private readonly double _tube;
        private readonly double _tolerance;
        private readonly double _roundoff;
        private readonly double _scale;
        private readonly List<RadialSurfaceIntersectionCurve> _curves = [];
        private readonly List<SurfaceIntersectionSample> _points = [];

        public TorusRadialSection(TorusFaceLabel torus, Bounds2d torusDomain, PairChart radial, double tolerance)
        {
            ArgumentNullException.ThrowIfNull(torus);
            if (!(torus.MajorRadius > 0 && double.IsFinite(torus.MajorRadius) && torus.MinorRadius > 0 &&
                  double.IsFinite(torus.MinorRadius) && Math.Abs(torus.TubeStartRadians) <= Math.Tau))
                throw new ArgumentOutOfRangeException(nameof(torus));
            if (!IsOneTurn(torusDomain.Width) || !IsOneTurn(torusDomain.Height))
                throw new ArgumentOutOfRangeException(nameof(torusDomain));
            var (s, c) = Math.SinCos(torusDomain.Min.X);
            var x = torus.Frame.XAxis.Scale(c).Add(torus.Frame.YAxis.Scale(s));
            if (!Frame3d.TryCreateFromStep(torus.Frame.Origin, torus.Frame.ZAxis, x, out _frame))
                throw new ArithmeticException("The torus sweep frame cannot be represented.");
            _radial = radial;
            _major = torus.MajorRadius;
            _minor = torus.MinorRadius;
            _phase = Math.IEEERemainder(torus.TubeStartRadians + Math.IEEERemainder(torusDomain.Min.Y, Math.Tau), Math.Tau);
            _sweep = torusDomain.Width >= Math.Tau - AngularRoundoff ? Math.Tau : torusDomain.Width;
            _tube = torusDomain.Height >= Math.Tau - AngularRoundoff ? Math.Tau : torusDomain.Height;
            _toRadial = new(_frame, radial.Frame);
            _toTorus = new(radial.Frame, _frame);
            _tolerance = tolerance;
            _scale = Math.Max(Math.Max(_major, _minor), Math.Max(MaximumRadialSize(radial), _toRadial.Origin.MaximumMagnitude));
            if (!double.IsFinite(_scale))
                throw new ArithmeticException("The relative torus and radial charts cannot be represented.");
            _roundoff = Math.Min(tolerance / 16, AngularRoundoff * _scale);
            _torus = SurfaceSplineForm.Create(new TorusFaceLabel(_frame, _major, _minor, _phase), new(0, 0, _sweep, _tube));

            static bool IsOneTurn(double width) => width > 0 && width <= Math.Tau * (1 + AngularRoundoff);
        }

        public RadialSurfaceIntersection Intersect()
        {
            var parallel = _toRadial.Z.Cross(new(0, 0, 1)).Length * Math.Max(_major, _minor) <= _roundoff;
            if (parallel && double.Hypot(_toRadial.Origin.X, _toRadial.Origin.Y) <= _roundoff)
                AddCoaxialSections();
            else
            {
                _parallelCylinder = parallel && _radial.Slope == 0;
                if (!_parallelCylinder || !TryParallelCylinderContact())
                    TraceGeneralSections();
            }
            var points = _points.Where(point => !_curves.Any(curve =>
                curve.Curve.ControlPoints[0].OffsetFrom(point.Point).Length <= _tolerance / 8 ||
                curve.Curve.ControlPoints[^1].OffsetFrom(point.Point).Length <= _tolerance / 8)).ToArray();
            return new(_torus, _radial.Form, false, _curves.ToArray(), points, []);
        }

        private double Parameter(double angle, bool sweep)
        {
            var u = ConicSplineForm.ParameterAtAngle(Math.Clamp(angle, 0, sweep ? _sweep : _tube));
            var knot = Math.Round(u);
            if (Math.Abs(u - knot) <= 64 * AngularRoundoff)
                u = knot;
            return (sweep ? _torus.ModeledDomain.U : _torus.ModeledDomain.V).Clamp(u);
        }

        private Point2d TorusUv(double u, double v) => new(Parameter(u, true), Parameter(v, false));

        private Point3d RadialPoint(double u, double v)
        {
            var (s, c) = PlanarConic.SinCos(u);
            var (sv, cv) = PlanarConic.SinCos(v + _phase);
            var radius = Math.FusedMultiplyAdd(_minor, cv, _major);
            return _toRadial.Point(new(radius * c, radius * s, _minor * sv));
        }

        private static double Angle(Point3d local) => NormalizeSectionAngle(Math.Atan2(local.Y, local.X));

        private bool InsideRadial(Point3d point) => SectionContains(_radial.Heights, point.Z) &&
            (double.Hypot(point.X, point.Y) <= _roundoff || Angle(point) <= _radial.Width + AngularRoundoff);

        private void AddContact(double sweep, double tube)
        {
            var local = RadialPoint(sweep, tube);
            if (!InsideRadial(local))
                return;
            var uv = TorusUv(sweep, tube);
            var p = _torus.Spline.Evaluate(uv.X, uv.Y);
            if (_points.Any(point => point.Point.OffsetFrom(p).Length <= _tolerance / 8))
                return;
            var angle = double.Hypot(local.X, local.Y) <= _roundoff ? 0 : Angle(local);
            var h = _radial.Heights.Clamp(local.Z);
            var other = new Point2d(_radial.ToU(angle), h);
            RequireLift(BoundRadialPoint(_radial, other.X, other.Y, p));
            _points.Add(new(p, uv, other));
        }

        private void RequireLift(double bound)
        {
            if (!(bound <= _tolerance))
                throw new ArithmeticException("A torus and radial intersection cannot be lifted within tolerance.");
        }
    }
}
