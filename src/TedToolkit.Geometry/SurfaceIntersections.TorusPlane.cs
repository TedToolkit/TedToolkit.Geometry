// Adapts Torus::intersect_with_plane and the circular generator branch of WR-721.

namespace TedToolkit.Geometry;

/// <summary>A bounded torus section with both parameter curves on the spatial interval.</summary>
/// <param name="Curve">The spatial rational spline.</param>
/// <param name="TorusParameters">The UV curve on the result's rational torus chart.</param>
/// <param name="PlaneParameters">The UV curve in the caller's affine plane chart.</param>
/// <param name="PlaneLiftDeviationBound">The enclosed model-space error of the plane lift.</param>
/// <param name="IsTangent">Whether the plane is tangent along the piece.</param>
public sealed record TorusPlaneIntersectionCurve(BSplineCurve Curve, BSplineCurve TorusParameters,
    BSplineCurve PlaneParameters, double PlaneLiftDeviationBound, bool IsTangent)
{
    /// <summary>Gets an enclosure for the torus lift error from fitting a traced section.</summary>
    public double TorusLiftDeviationBound { get; init; }
}

/// <summary>The bounded intersection of a torus and an affine plane rectangle.</summary>
public sealed class TorusPlaneIntersection
{
    private readonly TorusPlaneIntersectionCurve[] _curves;
    private readonly SurfaceIntersectionSample[] _points;

    internal TorusPlaneIntersection(SurfaceSplineForm torus, TorusPlaneIntersectionCurve[] curves,
        SurfaceIntersectionSample[] points)
    {
        Torus = torus;
        _curves = curves;
        _points = points;
    }

    /// <summary>Gets the rational support in which the first UV coordinates are expressed.</summary>
    public SurfaceSplineForm Torus { get; }

    /// <summary>Gets the nonzero-length pieces.</summary>
    public ReadOnlySpan<TorusPlaneIntersectionCurve> Curves => _curves;

    /// <summary>Gets isolated contacts, including collapsed circular sections.</summary>
    public ReadOnlySpan<SurfaceIntersectionSample> Points => _points;
}

public static partial class SurfaceIntersections
{
    /// <summary>Intersects a bounded ring torus and an affine plane rectangle.</summary>
    /// <param name="torus">The ring torus, including its sweep frame and tube phase.</param>
    /// <param name="torusDomain">Two increasing angular intervals in radians, each at most one turn.</param>
    /// <param name="plane">The plane expressed in its original affine axes.</param>
    /// <param name="planeDomain">The finite positive-width rectangle in the plane coordinates.</param>
    /// <param name="tolerance">The finite positive model-space tolerance for contact and both parameter-curve lifts.</param>
    /// <returns>Clipped rational arcs and isolated contacts with corresponding UV data.</returns>
    /// <exception cref="ArgumentNullException">Either support is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A rectangle or the tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">A section or its lift cannot be represented within tolerance.</exception>
    public static TorusPlaneIntersection IntersectTorusPlane(TorusSurface3d torus, Bounds2d torusDomain,
        PlanarSurface3d plane, Bounds2d planeDomain, double tolerance = 1e-6)
    {
        ArgumentNullException.ThrowIfNull(torus);
        var label = new TorusFaceLabel(torus.Frame, torus.MajorRadius, torus.MinorRadius, torus.TubeStartRadians);
        return IntersectTorusPlane(label, torusDomain, plane, planeDomain, tolerance);
    }

    /// <summary>Intersects a bounded ring, horn, or spindle torus and an affine plane rectangle.</summary>
    /// <param name="torus">The face label with positive finite radii and a tube phase within one turn of zero.</param>
    /// <param name="torusDomain">Two increasing angular intervals in radians, each at most one turn.</param>
    /// <param name="plane">The plane expressed in its original affine axes.</param>
    /// <param name="planeDomain">The finite positive-width rectangle in the plane coordinates.</param>
    /// <param name="tolerance">The finite positive model-space tolerance for contact and both parameter-curve lifts.</param>
    /// <returns>Clipped rational arcs and isolated contacts with corresponding UV data.</returns>
    /// <remarks>Planes normal to or containing the axis give exact circular sections.
    /// General sections trace the tube angles over the sweep. A seam or a sweep turning point can end a piece.
    /// The chart starts at the supplied minima on both angular axes.
    /// The signed radial coordinate of the torus is retained for spindle sections.</remarks>
    /// <exception cref="ArgumentNullException">Either support is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A radius, phase, rectangle, or tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">A section or its lift cannot be represented within tolerance.</exception>
    public static TorusPlaneIntersection IntersectTorusPlane(TorusFaceLabel torus, Bounds2d torusDomain,
        PlanarSurface3d plane, Bounds2d planeDomain, double tolerance = 1e-6)
    {
        ArgumentNullException.ThrowIfNull(torus);
        ArgumentNullException.ThrowIfNull(plane);
        ValidateSectionTolerance(tolerance);
        if (!(torus.MajorRadius > 0 && double.IsFinite(torus.MajorRadius) &&
              torus.MinorRadius > 0 && double.IsFinite(torus.MinorRadius) &&
              Math.Abs(torus.TubeStartRadians) <= Math.Tau))
            throw new ArgumentOutOfRangeException(nameof(torus));
        if (!(ValidAngularWidth(torusDomain.Width) && ValidAngularWidth(torusDomain.Height)))
            throw new ArgumentOutOfRangeException(nameof(torusDomain));
        if (!(planeDomain.Width > 0 && double.IsFinite(planeDomain.Width) &&
              planeDomain.Height > 0 && double.IsFinite(planeDomain.Height)))
            throw new ArgumentOutOfRangeException(nameof(planeDomain));
        return new TorusPlaneSection(torus, torusDomain, plane, planeDomain, tolerance).Intersect();

        static bool ValidAngularWidth(double width) => width > 0 && width <= Math.Tau * (1 + AngularRoundoff);
    }

    private sealed partial class TorusPlaneSection
    {
        private readonly Frame3d _frame;
        private readonly double _major;
        private readonly double _minor;
        private readonly double _phase;
        private readonly double _sweep;
        private readonly double _tube;
        private readonly double _tolerance;
        private readonly SurfaceSplineForm _chart;
        private readonly PlanarSurface3d _plane;
        private readonly Bounds2d _planeDomain;
        private readonly Vector3d _normal;
        private readonly double _offset;
        private readonly List<TorusPlaneIntersectionCurve> _curves = [];
        private readonly List<SurfaceIntersectionSample> _points = [];

        public TorusPlaneSection(TorusFaceLabel torus, Bounds2d domain, PlanarSurface3d plane, Bounds2d planeDomain,
            double tolerance, bool useOwnArcs = false)
        {
            var source = torus.Frame;
            var (sine, cosine) = Math.SinCos(domain.U.Min);
            var start = source.XAxis.Scale(cosine).Add(source.YAxis.Scale(sine));
            if (!Frame3d.TryCreateFromStep(source.Origin, source.ZAxis, start, out _frame) ||
                !plane.AxisU.TryNormalizeDirection(out var planeU) || !plane.AxisV.TryNormalizeDirection(out var planeV) ||
                !planeU.Cross(planeV).TryNormalizeDirection(out var worldNormal))
                throw new ArithmeticException("The torus or plane frame cannot be represented.");
            _major = torus.MajorRadius;
            _minor = torus.MinorRadius;
            _phase = Math.IEEERemainder(torus.TubeStartRadians + Math.IEEERemainder(domain.V.Min, Math.Tau), Math.Tau);
            _sweep = domain.Width >= Math.Tau - AngularRoundoff ? Math.Tau : domain.Width;
            _tube = domain.Height >= Math.Tau - AngularRoundoff ? Math.Tau : domain.Height;
            _tolerance = tolerance;
            _plane = plane;
            _planeDomain = planeDomain;
            _normal = _frame.ToLocal(worldNormal);
            _offset = plane.Origin.OffsetFrom(_frame.Origin).Dot(worldNormal);
            if (!double.IsFinite(_offset))
                throw new ArithmeticException("The torus offset from the plane cannot be represented.");
            var label = new TorusFaceLabel(_frame, _major, _minor, _phase);
            var bounds = new Bounds2d(0, 0, _sweep, _tube);
            _chart = useOwnArcs ? SurfaceSplineForm.CreateOnOwnArcs(label, bounds) : SurfaceSplineForm.Create(label, bounds);
        }

        public TorusPlaneIntersection Intersect()
        {
            var transverse = double.Hypot(_normal.X, _normal.Y);
            if (transverse <= AngularRoundoff && transverse * (_major + _minor) <= _tolerance / 8)
                AddLatitudes();
            else if (Math.Abs(_normal.Z) <= AngularRoundoff && Math.Abs(_offset) + Math.Abs(_normal.Z) * _minor <= _tolerance)
                AddMeridians();
            else if (!TryAddSupportingContact(transverse))
                AddGeneralSections(transverse);
            return new(_chart, _curves.ToArray(), _points.ToArray());
        }

        private void AddLatitudes()
        {
            var h = _offset / _normal.Z;
            var distance = Math.Abs(h);
            if (distance - _minor > _tolerance)
                return;
            var height = Math.Clamp(h, -_minor, _minor);
            var chord = distance < _minor ? CircularLineIntersection.HalfChordLength(_minor, distance) : 0;
            AddLatitude(chord, _major + chord);
            if (chord > 0)
            {
                // Preserve small inner latitudes near the collapsed circle of a horn.
                var inset = (height / _minor) * (height / (1 + chord / _minor));
                AddLatitude(-chord, (_major - _minor) + inset);
            }

            void AddLatitude(double x, double radius)
            {
                var angle = WrapTorusAngle(Math.Atan2(height, x) - _phase);
                if (angle > _tube + AngularRoundoff)
                    return;
                var v = ToParameter(angle, false);
                if (Math.Abs(radius) <= Math.Min(AngularRoundoff * Math.Max(_major, _minor), _tolerance / 8))
                {
                    AddPoint(new(_chart.ModeledDomain.U.Min, v));
                    return;
                }
                var center = _frame.Origin.Along(_frame.ZAxis, height);
                AddIsocurve(true, v, center, _frame.XAxis.Scale(radius), _frame.YAxis.Scale(radius), chord == 0);
            }
        }

        private bool TryAddSupportingContact(double transverse)
        {
            var reach = Math.FusedMultiplyAdd(_major, transverse, _minor * double.Hypot(transverse, _normal.Z));
            var gap = Math.Abs(_offset) - reach;
            if (gap > _tolerance)
                return true;
            if (gap < 0)
                return false;

            var side = Math.CopySign(1, _offset);
            var u = WrapTorusAngle(Math.Atan2(side * _normal.Y, side * _normal.X));
            var v = WrapTorusAngle(Math.Atan2(side * _normal.Z, transverse) - _phase);
            if (u <= _sweep + AngularRoundoff && v <= _tube + AngularRoundoff)
                AddPoint(new(ToParameter(u, true), ToParameter(v, false)));
            return true;
        }

        private void AddMeridians()
        {
            var cuts = new List<CircleCut>();
            AddCircularRoots(cuts, 0, _normal.X, _normal.Y);
            var (sin, cos) = PlanarConic.SinCos(_phase);
            var axis = _frame.ZAxis;
            foreach (var cut in cuts)
            {
                var angle = cut.Angle;
                if (angle > _sweep + AngularRoundoff)
                    continue;
                var (sine, cosine) = PlanarConic.SinCos(angle);
                var radial = _frame.XAxis.Scale(cosine).Add(_frame.YAxis.Scale(sine));
                var center = _frame.Origin.Along(radial, _major);
                var x = radial.Scale(cos * _minor).Add(axis.Scale(sin * _minor));
                var y = radial.Scale(-sin * _minor).Add(axis.Scale(cos * _minor));
                AddIsocurve(false, ToParameter(angle, true), center, x, y, false);
            }
        }

        private void AddIsocurve(bool varyingSweep, double fixedParameter, Point3d center, Vector3d cosine,
            Vector3d sine, bool tangent)
        {
            var offset = ProjectToPlane(_plane, center);
            var x = ProjectVector(cosine);
            var y = ProjectVector(sine);
            var width = varyingSweep ? _sweep : _tube;
            var u = new SectionHarmonic(offset.X, x.X, y.X);
            var v = new SectionHarmonic(offset.Y, x.Y, y.Y);
            var cuts = new List<CircleCut> { new(0, true) };
            if (width < Math.Tau)
                cuts.Add(new(width, false));
            AddClipCuts(cuts, _planeDomain.U, u.Constant, u.Cosine, u.Sine);
            AddClipCuts(cuts, _planeDomain.V, v.Constant, v.Cosine, v.Sine);
            SnapRadialCuts(cuts, width);
            var unit = new Circle3d(Frame3d.Identity, 1);
            var parts = ClipCircle(unit, cuts, point =>
                (width == Math.Tau || CircleAngle(unit, point) <= width + AngularRoundoff) &&
                SectionContains(_planeDomain.U, u.At(point)) && SectionContains(_planeDomain.V, v.At(point)));
            foreach (var part in parts.Arcs)
            {
                var first = ToParameter(part.Min, varyingSweep);
                var last = ToParameter(part.Max, varyingSweep);
                if (!(first < last))
                    throw new ArithmeticException("A section interval collapses in the torus chart.");
                var range = new ParameterInterval(first, last);
                var curve = varyingSweep ? _chart.Spline.CreateIsoCurveAtV(fixedParameter, range) :
                    _chart.Spline.CreateIsoCurveAtU(fixedParameter, range);
                var a = Coordinates(first);
                var b = Coordinates(last);
                var trim = new BSplineCurve(1, [new(a.X, a.Y, 0), new(b.X, b.Y, 0)], [first, first, last, last]);
                AddCurve(curve, trim, tangent);
            }
            foreach (var unitPoint in parts.Points)
                AddPoint(Coordinates(ToParameter(CircleAngle(unit, unitPoint), varyingSweep)));

            Point2d Coordinates(double varying) => varyingSweep ? new(varying, fixedParameter) : new(fixedParameter, varying);
        }

        private Point2d ProjectVector(Vector3d vector) => SurfaceProjector.ProjectPlaneDisplacement(_plane, vector) ??
            throw new ArithmeticException("The torus section direction cannot be represented in the plane chart.");

        private double ToParameter(double angle, bool sweep) =>
            (sweep ? _chart.ModeledDomain.U : _chart.ModeledDomain.V).Clamp(ConicSplineForm.ParameterAtAngle(angle));

        private void AddCurve(BSplineCurve curve, BSplineCurve torusTrim, bool tangent)
        {
            var (planeTrim, bound) = ProjectSectionToPlane(_plane, curve, _tolerance);
            _curves.Add(new(curve, torusTrim, planeTrim, bound, tangent));
        }

        private void AddPoint(Point2d uv)
        {
            var point = _chart.Spline.Evaluate(uv.X, uv.Y);
            var inPlane = ProjectToPlane(_plane, point);
            if (!SectionContains(_planeDomain.U, inPlane.X) || !SectionContains(_planeDomain.V, inPlane.Y) ||
                _points.Any(candidate => candidate.Point == point))
                return;
            inPlane = _planeDomain.Clamp(inPlane);
            if (!(BoundPlaneLift(_plane, inPlane, point) <= _tolerance))
                throw new ArithmeticException("The isolated contact cannot be represented within tolerance.");
            _points.Add(new(point, uv, inPlane));
        }

        private static double WrapTorusAngle(double angle) => NormalizeCircleCut(Math.IEEERemainder(angle, Math.Tau));
    }
}
