// Follows the bounded intersection contract of SolidCore's surface/surface/p2.rs.

namespace TedToolkit.Geometry;

/// <summary>A bounded sphere and torus section in space and in both rational charts.</summary>
/// <param name="Curve">The spatial spline.</param>
/// <param name="SphereParameters">The sphere's UV spline.</param>
/// <param name="TorusParameters">The torus's UV spline.</param>
/// <param name="SphereLiftDeviationBound">The enclosed model-space lift error on the sphere.</param>
/// <param name="TorusLiftDeviationBound">The enclosed model-space lift error on the torus.</param>
/// <param name="IsTangent">Whether the supporting surfaces have coincident tangent planes along the piece.</param>
public sealed record SphereTorusIntersectionCurve(BSplineCurve Curve, BSplineCurve SphereParameters, BSplineCurve TorusParameters,
    double SphereLiftDeviationBound, double TorusLiftDeviationBound, bool IsTangent);

/// <summary>The intersection of a bounded sphere and a bounded torus.</summary>
public sealed class SphereTorusIntersection
{
    private readonly SphereTorusIntersectionCurve[] _curves;
    private readonly SurfaceIntersectionSample[] _points;

    internal SphereTorusIntersection(SurfaceSplineForm sphere, SurfaceSplineForm torus,
        SphereTorusIntersectionCurve[] curves, SurfaceIntersectionSample[] points)
    {
        Sphere = sphere;
        Torus = torus;
        _curves = curves;
        _points = points;
    }

    /// <summary>Gets the rational sphere chart.</summary>
    public SurfaceSplineForm Sphere { get; }

    /// <summary>Gets the rational torus chart.</summary>
    public SurfaceSplineForm Torus { get; }

    /// <summary>Gets the nonzero-length pieces with both UV curves on shared parameter intervals.</summary>
    public ReadOnlySpan<SphereTorusIntersectionCurve> Curves => _curves;

    /// <summary>Gets isolated contacts in space and in both charts, with sphere coordinates first.</summary>
    public ReadOnlySpan<SurfaceIntersectionSample> Points => _points;
}

public static partial class SurfaceIntersections
{
    /// <summary>Intersects a bounded sphere and a bounded ring torus.</summary>
    /// <param name="sphere">The sphere and its longitude frame.</param>
    /// <param name="sphereDomain">The sphere's longitude and latitude intervals in radians.</param>
    /// <param name="torus">The torus and its sweep frame and tube phase.</param>
    /// <param name="torusDomain">The sweep and tube angle intervals in radians, each of at most one turn.</param>
    /// <param name="tolerance">The finite positive model-space bound for either lift.</param>
    /// <returns>Clipped sections and isolated contacts in both rational charts.</returns>
    /// <exception cref="ArgumentNullException">Either surface is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A domain or the tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">A section cannot be represented within tolerance.</exception>
    public static SphereTorusIntersection IntersectSphereTorus(SphereSurface3d sphere, Bounds2d sphereDomain,
        TorusSurface3d torus, Bounds2d torusDomain, double tolerance = 1e-6)
    {
        ArgumentNullException.ThrowIfNull(torus);
        return IntersectSphereTorus(sphere, sphereDomain,
            new TorusFaceLabel(torus.Frame, torus.MajorRadius, torus.MinorRadius, torus.TubeStartRadians), torusDomain, tolerance);
    }

    /// <summary>Intersects a bounded sphere with a bounded ring, horn, or spindle torus.</summary>
    /// <param name="sphere">The sphere and its longitude frame.</param>
    /// <param name="sphereDomain">The sphere's longitude and latitude intervals in radians.</param>
    /// <param name="torus">The torus face label, with finite positive radii and a tube phase within one turn of zero.</param>
    /// <param name="torusDomain">The sweep and tube angle intervals in radians, each of at most one turn.</param>
    /// <param name="tolerance">The finite positive model-space bound for either lift.</param>
    /// <returns>Clipped sections and isolated contacts in both rational charts.</returns>
    /// <remarks>
    /// The torus chart starts at the supplied minima and retains the signed radius of a spindle torus.
    /// The coaxial generator intersection uses the sphere's pole-to-pole meridian.
    /// </remarks>
    /// <exception cref="ArgumentNullException">Either surface is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A domain, radius, phase, or tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">A section cannot be represented within tolerance.</exception>
    public static SphereTorusIntersection IntersectSphereTorus(SphereSurface3d sphere, Bounds2d sphereDomain,
        TorusFaceLabel torus, Bounds2d torusDomain, double tolerance = 1e-6)
    {
        ArgumentNullException.ThrowIfNull(sphere);
        ArgumentNullException.ThrowIfNull(torus);
        ValidateSphereDomain(sphereDomain, nameof(sphereDomain));
        ValidateSectionTolerance(tolerance);
        if (!(torus.MajorRadius > 0 && double.IsFinite(torus.MajorRadius) &&
              torus.MinorRadius > 0 && double.IsFinite(torus.MinorRadius) && Math.Abs(torus.TubeStartRadians) <= Math.Tau))
            throw new ArgumentOutOfRangeException(nameof(torus));
        if (!(ValidWidth(torusDomain.Width) && ValidWidth(torusDomain.Height)))
            throw new ArgumentOutOfRangeException(nameof(torusDomain));
        return new SphereTorusSection(new(sphere, sphereDomain), sphere.Radius, torus, torusDomain, tolerance).Intersect();

        static bool ValidWidth(double width) => width > 0 && width <= Math.Tau * (1 + AngularRoundoff);
    }

    private sealed partial class SphereTorusSection
    {
        private readonly SphereSectionChart _sphere;
        private readonly SurfaceSplineForm _torus;
        private readonly Frame3d _frame;
        private readonly Point3d _center;
        private readonly double _sphereRadius;
        private readonly double _major;
        private readonly double _minor;
        private readonly double _phase;
        private readonly double _sweep;
        private readonly double _tube;
        private readonly double _tolerance;
        private readonly double _roundoff;
        private readonly double _scale;
        private readonly double _offset;
        private readonly List<SphereTorusIntersectionCurve> _curves = [];
        private readonly List<SurfaceIntersectionSample> _points = [];
        private readonly List<double> _sharedPoles = [];

        public SphereTorusSection(SphereSectionChart sphere, double radius, TorusFaceLabel torus, Bounds2d domain, double tolerance)
        {
            var (s, c) = Math.SinCos(domain.Min.X);
            var x = torus.Frame.XAxis.Scale(c).Add(torus.Frame.YAxis.Scale(s));
            if (!Frame3d.TryCreateFromStep(torus.Frame.Origin, torus.Frame.ZAxis, x, out _frame))
                throw new ArithmeticException("The torus sweep frame cannot be represented.");
            _sphere = sphere;
            _sphereRadius = radius;
            _center = _frame.ToLocal(sphere.Frame.Origin);
            _major = torus.MajorRadius;
            _minor = torus.MinorRadius;
            _phase = Math.IEEERemainder(torus.TubeStartRadians + Math.IEEERemainder(domain.Min.Y, Math.Tau), Math.Tau);
            _sweep = domain.Width >= Math.Tau - AngularRoundoff ? Math.Tau : domain.Width;
            _tube = domain.Height >= Math.Tau - AngularRoundoff ? Math.Tau : domain.Height;
            _tolerance = tolerance;
            _offset = double.Hypot(_center.X, _center.Y);
            _scale = Math.Max(Math.Max(_major, _minor), Math.Max(_sphereRadius, Math.Max(_offset, Math.Abs(_center.Z))));
            if (!double.IsFinite(_scale))
                throw new ArithmeticException("The sphere center cannot be represented in the torus frame.");
            _roundoff = Math.Min(tolerance / 16, AngularRoundoff * _scale);
            _torus = SurfaceSplineForm.Create(new TorusFaceLabel(_frame, _major, _minor, _phase), new(0, 0, _sweep, _tube));
        }

        public SphereTorusIntersection Intersect()
        {
            AddSharedPoles();
            if (TryCommonMeridians())
                return Result();
            if (_offset <= _roundoff)
                AddCoaxialRings();
            else if (!TrySupportingContact())
                TraceSections();
            return Result();
        }

        private SphereTorusIntersection Result()
        {
            var points = _points.Where(sample => !_curves.Any(curve =>
                curve.Curve.ControlPoints[0].OffsetFrom(sample.Point).Length <= _roundoff ||
                curve.Curve.ControlPoints[^1].OffsetFrom(sample.Point).Length <= _roundoff)).ToArray();
            return new(_sphere.Form, _torus, _curves.ToArray(), points);
        }

        private double ToTorusParameter(double angle, bool sweep)
        {
            var parameter = ConicSplineForm.ParameterAtAngle(Math.Clamp(angle, 0, sweep ? _sweep : _tube));
            var knot = Math.Round(parameter);
            if (Math.Abs(parameter - knot) <= 64 * AngularRoundoff)
                parameter = knot;
            return (sweep ? _torus.ModeledDomain.U : _torus.ModeledDomain.V).Clamp(parameter);
        }

        private Point2d TorusUv(double sweep, double tube) => new(ToTorusParameter(sweep, true), ToTorusParameter(tube, false));

        private void AddPoint(double sweep, double tube)
        {
            var uv = TorusUv(sweep, tube);
            var point = _torus.Spline.Evaluate(uv.X, uv.Y);
            if (!_sphere.Contains(point) || _points.Any(existing => existing.Point.OffsetFrom(point).Length <= _roundoff))
                return;
            var spherical = _sphere.Coordinates(point);
            if (!(_sphere.Form.Spline.Evaluate(spherical.X, spherical.Y).OffsetFrom(point).Length <= _tolerance))
                throw new ArithmeticException("An isolated sphere and torus contact cannot be lifted within tolerance.");
            _points.Add(new(point, spherical, uv));
        }
    }
}
