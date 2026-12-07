// Adapts the parallel cylinder sections and axial clipping of SolidCore's surface/cone/p3.rs.

namespace TedToolkit.Geometry;

/// <summary>A bounded section with parameter curves on both radial supports.</summary>
/// <param name="Curve">The spatial section as a spline.</param>
/// <param name="FirstParameters">The first rational chart's UV curve.</param>
/// <param name="SecondParameters">The second rational chart's UV curve.</param>
/// <param name="LiftDeviationBound">The enclosed error of either lift to the spatial spline.</param>
/// <param name="IsTangent">Whether distinct supporting surfaces touch along this curve.</param>
public sealed record RadialSurfaceIntersectionCurve(BSplineCurve Curve, BSplineCurve FirstParameters,
    BSplineCurve SecondParameters, double LiftDeviationBound, bool IsTangent);

/// <summary>A chart-bounded part of a common region on two surfaces of revolution.</summary>
/// <param name="FirstDomain">The common part in the first rational chart.</param>
/// <param name="SecondDomain">The common part in the second rational chart.</param>
/// <param name="ReversesAxes">Whether the second chart reverses both increasing parameter directions.</param>
public readonly record struct RadialSurfaceOverlap(Bounds2d FirstDomain, Bounds2d SecondDomain, bool ReversesAxes);

/// <summary>Curves, isolated contacts, and common regions of two bounded radial surfaces.</summary>
public sealed class RadialSurfaceIntersection
{
    private readonly RadialSurfaceIntersectionCurve[] _curves;
    private readonly SurfaceIntersectionSample[] _points;
    private readonly RadialSurfaceOverlap[] _overlaps;

    internal RadialSurfaceIntersection(SurfaceSplineForm first, SurfaceSplineForm second, bool coincident,
        RadialSurfaceIntersectionCurve[] curves, SurfaceIntersectionSample[] points, RadialSurfaceOverlap[] overlaps)
    {
        FirstSurface = first;
        SecondSurface = second;
        SupportingSurfacesCoincident = coincident;
        _curves = curves;
        _points = points;
        _overlaps = overlaps;
    }

    /// <summary>Gets the rational chart of the first surface.</summary>
    public SurfaceSplineForm FirstSurface { get; }

    /// <summary>Gets the rational chart of the second surface.</summary>
    public SurfaceSplineForm SecondSurface { get; }

    /// <summary>Gets whether the radial profiles and axes agree over the common parameter range.</summary>
    public bool SupportingSurfacesCoincident { get; }

    /// <summary>Gets the sections, including actual boundaries of any common regions.</summary>
    /// <remarks>A seam can divide a curve or region. An artificial seam inside a common region adds no boundary curve.</remarks>
    public ReadOnlySpan<RadialSurfaceIntersectionCurve> Curves => _curves;

    /// <summary>Gets isolated contacts in both rational charts.</summary>
    public ReadOnlySpan<SurfaceIntersectionSample> Points => _points;

    /// <summary>Gets the positive-area overlap rectangles split at the chart seams.</summary>
    public ReadOnlySpan<RadialSurfaceOverlap> Overlaps => _overlaps;
}

public static partial class SurfaceIntersections
{
    /// <summary>Intersects two bounded circular cylinders with parallel or antiparallel axes.</summary>
    /// <param name="first">The first cylinder.</param>
    /// <param name="firstDomain">Its increasing angle interval of at most one turn, in radians, and finite height interval.</param>
    /// <param name="second">The second cylinder.</param>
    /// <param name="secondDomain">Its increasing angle interval of at most one turn, in radians, and finite height interval.</param>
    /// <param name="tolerance">The finite positive model distance for contacts and both lifts.</param>
    /// <returns>Clipped generators, isolated contacts, or a common region.</returns>
    /// <exception cref="ArgumentNullException">Either cylinder is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">An interval or the tolerance is invalid.</exception>
    /// <exception cref="ArgumentException">The axis directions are nonparallel at the supplied tolerance.</exception>
    /// <exception cref="ArithmeticException">A section cannot be represented with the required lifts.</exception>
    public static RadialSurfaceIntersection IntersectParallelCylinders(CylinderSurface3d first, Bounds2d firstDomain,
        CylinderSurface3d second, Bounds2d secondDomain, double tolerance = 1e-6)
    {
        ArgumentNullException.ThrowIfNull(first);
        ArgumentNullException.ThrowIfNull(second);
        ValidateSectionTolerance(tolerance);
        return new RadialPairSection(new(first.Frame, first.Radius, 0, firstDomain, nameof(firstDomain)),
            new(second.Frame, second.Radius, 0, secondDomain, nameof(secondDomain)), tolerance).Intersect(false);
    }

    /// <summary>Intersects a bounded cone and cylinder that share an axis within tolerance.</summary>
    /// <param name="cone">The cone with nonnegative radii over its height interval.</param>
    /// <param name="coneDomain">Its increasing angle interval of at most one turn, in radians, and finite height interval.</param>
    /// <param name="cylinder">The coaxial cylinder.</param>
    /// <param name="cylinderDomain">Its increasing angle interval of at most one turn, in radians, and finite height interval.</param>
    /// <param name="tolerance">The finite positive model distance for axis coincidence and both lifts.</param>
    /// <returns>Clipped circular sections or isolated contacts on rational charts.</returns>
    /// <exception cref="ArgumentNullException">Either surface is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">An interval or the tolerance is invalid.</exception>
    /// <exception cref="ArgumentException">The axes are not coaxial within tolerance.</exception>
    /// <exception cref="ArithmeticException">A section cannot be represented with the required lifts.</exception>
    public static RadialSurfaceIntersection IntersectCoaxial(ConeSurface3d cone, Bounds2d coneDomain,
        CylinderSurface3d cylinder, Bounds2d cylinderDomain, double tolerance = 1e-6)
    {
        ArgumentNullException.ThrowIfNull(cone);
        ArgumentNullException.ThrowIfNull(cylinder);
        ValidateSectionTolerance(tolerance);
        return new RadialPairSection(new(cone.Frame, cone.RadiusAtOrigin, cone.HalfAngleRadians, coneDomain, nameof(coneDomain)),
            new(cylinder.Frame, cylinder.Radius, 0, cylinderDomain, nameof(cylinderDomain)), tolerance).Intersect(true);
    }

    /// <summary>Intersects a bounded cylinder and cone that share an axis within tolerance.</summary>
    /// <param name="cylinder">The coaxial cylinder.</param>
    /// <param name="cylinderDomain">Its increasing angle interval of at most one turn, in radians, and finite height interval.</param>
    /// <param name="cone">The cone with nonnegative radii over its height interval.</param>
    /// <param name="coneDomain">Its increasing angle interval of at most one turn, in radians, and finite height interval.</param>
    /// <param name="tolerance">The finite positive model distance for axis coincidence and both lifts.</param>
    /// <returns>Clipped circular sections or isolated contacts on rational charts.</returns>
    /// <exception cref="ArgumentNullException">Either surface is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">An interval or the tolerance is invalid.</exception>
    /// <exception cref="ArgumentException">The axes are not coaxial within tolerance.</exception>
    /// <exception cref="ArithmeticException">A section cannot be represented with the required lifts.</exception>
    public static RadialSurfaceIntersection IntersectCoaxial(CylinderSurface3d cylinder, Bounds2d cylinderDomain,
        ConeSurface3d cone, Bounds2d coneDomain, double tolerance = 1e-6)
    {
        ArgumentNullException.ThrowIfNull(cylinder);
        ArgumentNullException.ThrowIfNull(cone);
        ValidateSectionTolerance(tolerance);
        return new RadialPairSection(new(cylinder.Frame, cylinder.Radius, 0, cylinderDomain, nameof(cylinderDomain)),
            new(cone.Frame, cone.RadiusAtOrigin, cone.HalfAngleRadians, coneDomain, nameof(coneDomain)), tolerance).Intersect(true);
    }

    /// <summary>Intersects two bounded conical nappes that share an axis within tolerance.</summary>
    /// <param name="first">The first cone.</param>
    /// <param name="firstDomain">The first angle and height intervals, with nonnegative radii.</param>
    /// <param name="second">The second cone.</param>
    /// <param name="secondDomain">The second angle and height intervals, with nonnegative radii.</param>
    /// <param name="tolerance">The finite positive model distance for coincidence and both lifts.</param>
    /// <returns>Clipped circular sections, a common apex, or a common region.</returns>
    /// <exception cref="ArgumentNullException">Either cone is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">An interval or the tolerance is invalid.</exception>
    /// <exception cref="ArgumentException">The axes are not coaxial within tolerance.</exception>
    /// <exception cref="ArithmeticException">A section cannot be represented with the required lifts.</exception>
    public static RadialSurfaceIntersection IntersectCoaxial(ConeSurface3d first, Bounds2d firstDomain,
        ConeSurface3d second, Bounds2d secondDomain, double tolerance = 1e-6)
    {
        ArgumentNullException.ThrowIfNull(first);
        ArgumentNullException.ThrowIfNull(second);
        ValidateSectionTolerance(tolerance);
        return new RadialPairSection(new(first.Frame, first.RadiusAtOrigin, first.HalfAngleRadians, firstDomain, nameof(firstDomain)),
            new(second.Frame, second.RadiusAtOrigin, second.HalfAngleRadians, secondDomain, nameof(secondDomain)), tolerance).Intersect(true);
    }

    private sealed class PairChart
    {
        private readonly double _radius;

        public PairChart(Frame3d frame, double radius, double halfAngle, Bounds2d domain, string name)
        {
            _radius = radius;
            Slope = Math.Tan(halfAngle);
            Heights = domain.V;
            if (!(domain.Width > 0 && domain.Width <= Math.Tau * (1 + AngularRoundoff) &&
                  domain.Height > 0 && double.IsFinite(domain.Height) &&
                  ValidRadius(Radius(Heights.Min)) && ValidRadius(Radius(Heights.Max))))
                throw new ArgumentOutOfRangeException(name);
            Width = domain.Width >= Math.Tau - AngularRoundoff ? Math.Tau : domain.Width;
            var (sin, cos) = Math.SinCos(domain.U.Min);
            var sweep = frame.XAxis.Scale(cos).Add(frame.YAxis.Scale(sin));
            if (!Frame3d.TryCreateFromStep(frame.Origin, frame.ZAxis, sweep, out var atSeam))
                throw new ArithmeticException("A radial chart frame cannot be represented.");
            Frame = atSeam;
            IBrepFaceLabel label = halfAngle == 0 ? new CylinderFaceLabel(Frame, radius) : new ConeFaceLabel(Frame, radius, halfAngle);
            Form = SurfaceSplineForm.Create(label, new(new(0, Width), Heights));

            static bool ValidRadius(double value) => value >= 0 && double.IsFinite(value);
        }

        public Frame3d Frame { get; }
        public double Slope { get; }
        public double Width { get; }
        public ParameterInterval Heights { get; }
        public SurfaceSplineForm Form { get; }

        public double Radius(double height) => _radius + Slope * height;

        public double ToU(double angle)
        {
            var parameter = ConicSplineForm.ParameterAtAngle(Math.Clamp(angle, 0, Width));
            var knot = Math.Round(parameter);
            if (Math.Abs(parameter - knot) <= AngularRoundoff)
                parameter = knot;
            return Form.ModeledDomain.U.Clamp(parameter);
        }

        public double AngleOf(Point3d point)
        {
            var local = Frame.ToLocal(point);
            return NormalizeCircleCut(Math.Atan2(local.Y, local.X));
        }
    }

    private sealed partial class RadialPairSection(PairChart first, PairChart second, double tolerance)
    {
        private readonly List<RadialSurfaceIntersectionCurve> _curves = [];
        private readonly List<SurfaceIntersectionSample> _points = [];
        private readonly List<RadialSurfaceOverlap> _overlaps = [];
        private readonly Vector3d _axis = first.Frame.ZAxis;
        private double _axisSign;
        private double _heightOffset;
        private double _angularOffset;
        private bool _coincident;

        public RadialSurfaceIntersection Intersect(bool requireCoaxial)
        {
            var otherAxis = second.Frame.ZAxis;
            var sine = _axis.Cross(otherAxis).Length;
            var reach = Math.Max(first.Heights.MaximumMagnitude, second.Heights.MaximumMagnitude);
            if (sine > 1e-6 || sine * reach > tolerance / 8)
                throw new ArgumentException("The radial axes must be parallel within the model tolerance.");
            _axisSign = _axis.Dot(otherAxis) < 0 ? -1 : 1;
            var separation = second.Frame.Origin.OffsetFrom(first.Frame.Origin);
            _heightOffset = separation.Dot(_axis);
            var step = new ParameterInterval(ToFirstHeight(second.Heights.Min), ToFirstHeight(second.Heights.Max));
            var lo = Math.Max(first.Heights.Min, step.Min);
            var hi = Math.Min(first.Heights.Max, step.Max);
            var mid = lo <= hi ? lo + (hi - lo) / 2 : first.Heights.Min + first.Heights.Length / 2;
            var relative = separation.Add(otherAxis.Scale(ToSecondHeight(mid))).Subtract(_axis.Scale(mid));
            var transverse = relative.Subtract(_axis.Scale(relative.Dot(_axis)));
            var distance = transverse.Length;
            if (!double.IsFinite(distance) || !double.IsFinite(step.Length))
                throw new ArithmeticException("The relative radial charts cannot be represented.");
            if (requireCoaxial && distance > tolerance)
                throw new ArgumentException("The radial surfaces must share an axis within the model tolerance.");
            _angularOffset = Math.Atan2(first.Frame.XAxis.Dot(second.Frame.YAxis), first.Frame.XAxis.Dot(second.Frame.XAxis));
            var slopeDifference = first.Slope - _axisSign * second.Slope;
            var radiusDifference = first.Radius(mid) - second.Radius(ToSecondHeight(mid));
            var radialDrift = lo < hi ? Math.Abs(slopeDifference) * (hi - lo) / 2 : 0;
            var slopeScale = Math.Max(1, Math.Max(Math.Abs(first.Slope), Math.Abs(second.Slope)));
            _coincident = Math.Abs(slopeDifference) <= AngularRoundoff * slopeScale &&
                distance + Math.Abs(radiusDifference) + radialDrift <= tolerance;

            if (lo > hi)
            {
                if (!requireCoaxial && !_coincident && lo - hi <= tolerance)
                {
                    var firstContact = first.Heights.Clamp(lo);
                    IntersectCylinderCircles(new(firstContact), transverse);
                }
            }
            else if (_coincident)
                IntersectCoincident(new(lo, hi));
            else if (requireCoaxial)
            {
                var station = slopeDifference != 0 ? mid - radiusDifference / slopeDifference : mid;
                var heights = new ParameterInterval(lo, hi);
                if (slopeDifference != 0 && double.IsFinite(station) &&
                    Math.Abs(station - heights.Clamp(station)) <= AngularRoundoff * Math.Max(reach, Math.Abs(station)))
                    AddCoaxialStation(heights.Clamp(station), CommonAngles());
            }
            else
                IntersectCylinderCircles(new(lo, hi), transverse);

            var roundoff = Math.Min(tolerance / 16, AngularRoundoff * Math.Max(first.Radius(mid), second.Radius(ToSecondHeight(mid))));
            _points.RemoveAll(point => _curves.Any(curve => curve.Curve.ControlPoints[0].OffsetFrom(point.Point).Length <= roundoff ||
                curve.Curve.ControlPoints[^1].OffsetFrom(point.Point).Length <= roundoff));
            return new(first.Form, second.Form, _coincident, _curves.ToArray(), _points.ToArray(), _overlaps.ToArray());
        }

        private void IntersectCylinderCircles(ParameterInterval heights, Vector3d transverse)
        {
            var h = heights.Min + heights.Length / 2;
            var frame = first.Frame.Translate(_axis.Scale(h));
            var c1 = new Circle3d(frame, first.Radius(h));
            var c2 = new Circle3d(frame.Translate(transverse), second.Radius(ToSecondHeight(h)));
            Span<Point3d> points = stackalloc Point3d[2];
            if (!c1.TryIntersectProjectedCircle(c2, points, out var count, out _, tolerance))
                throw new ArithmeticException("The cylinder cross sections cannot be intersected.");
            foreach (var point in points[..count])
            {
                var a = first.AngleOf(point);
                var b = second.AngleOf(point);
                if (a <= first.Width + AngularRoundoff && b <= second.Width + AngularRoundoff)
                    AddGenerator(a, b, heights, count == 1);
            }
        }

        private void IntersectCoincident(ParameterInterval heights)
        {
            var angles = CommonAngles();
            AddCoaxialStation(heights.Min, angles);
            if (heights.Length == 0)
                return;
            AddCoaxialStation(heights.Max, angles);
            var otherHeights = new ParameterInterval(second.Heights.Clamp(ToSecondHeight(heights.Min)),
                second.Heights.Clamp(ToSecondHeight(heights.Max)));
            foreach (var arc in angles.Arcs)
            {
                var mapping = UnwrappedSecondOffset(arc);
                var b0 = SecondAngle(arc.Min, mapping);
                var b1 = SecondAngle(arc.Max, mapping);
                var firstU = new ParameterInterval(first.ToU(arc.Min), first.ToU(arc.Max));
                var secondU = new ParameterInterval(second.ToU(b0), second.ToU(b1));
                if (firstU.Length > 0 && secondU.Length > 0 && otherHeights.Length > 0)
                    _overlaps.Add(new(new(firstU, heights), new(secondU, otherHeights), _axisSign < 0));
            }

            var endpoints = new List<double>();
            foreach (var arc in angles.Arcs)
            {
                Register(arc.Min);
                Register(arc.Max);
            }
            foreach (var point in angles.Points)
                Register(CircleAngle(UnitSectionCircle, point));
            foreach (var a in endpoints)
                AddGenerator(a, NormalizeSectionAngle(ToSecondAngle(a)), heights, false);

            void Register(double angle)
            {
                var a = NormalizeSectionAngle(angle);
                var b = NormalizeSectionAngle(ToSecondAngle(a));
                if ((IsAngularBoundary(first, a) || IsAngularBoundary(second, b)) &&
                    endpoints.All(existing => Math.Abs(existing - a) > AngularRoundoff))
                    endpoints.Add(a);
            }
        }

        private CircleSections CommonAngles()
        {
            var cuts = new List<CircleCut> { new(0, true), new(NormalizeSectionAngle(-_axisSign * _angularOffset), true) };
            if (first.Width < Math.Tau)
                cuts.Add(new(first.Width, false));
            if (second.Width < Math.Tau)
                cuts.Add(new(NormalizeSectionAngle(_axisSign * (second.Width - _angularOffset)), false));
            SnapRadialCuts(cuts, first.Width);
            return ClipCircle(UnitSectionCircle, cuts, point =>
            {
                var a = CircleAngle(UnitSectionCircle, point);
                var b = NormalizeSectionAngle(ToSecondAngle(a));
                return a <= first.Width + AngularRoundoff && b <= second.Width + AngularRoundoff;
            });
        }

        private void AddCoaxialStation(double height, CircleSections angles)
        {
            var otherHeight = second.Heights.Clamp(ToSecondHeight(height));
            var a = first.Radius(height);
            var b = second.Radius(otherHeight);
            if (Math.Max(a, b) == 0)
            {
                AddContact(0, height, 0, otherHeight);
                return;
            }
            foreach (var range in angles.Arcs)
                AddCircularSection(range, height, otherHeight);
            foreach (var point in angles.Points)
            {
                var angle = CircleAngle(UnitSectionCircle, point);
                AddContact(angle, height, NormalizeSectionAngle(ToSecondAngle(angle)), otherHeight);
            }
        }

        private void AddGenerator(double a, double b, ParameterInterval heights, bool tangent)
        {
            var b0 = second.Heights.Clamp(ToSecondHeight(heights.Min));
            var b1 = second.Heights.Clamp(ToSecondHeight(heights.Max));
            if (heights.Length == 0)
            {
                AddContact(a, heights.Min, b, b0);
                return;
            }
            var u0 = first.ToU(a);
            var u1 = second.ToU(b);
            var spline = first.Form.Spline.CreateIsoCurveAtU(u0, heights);
            var bound = Math.Max(
                Math.Max(BoundRadialPoint(first, u0, heights.Min, spline.ControlPoints[0]),
                    BoundRadialPoint(second, u1, b0, spline.ControlPoints[0])),
                Math.Max(BoundRadialPoint(first, u0, heights.Max, spline.ControlPoints[^1]),
                    BoundRadialPoint(second, u1, b1, spline.ControlPoints[^1])));
            RequireRadialLift(bound);
            double[] knots = [heights.Min, heights.Min, heights.Max, heights.Max];
            _curves.Add(new(spline, new(1, [new(u0, heights.Min, 0), new(u0, heights.Max, 0)], knots),
                new(1, [new(u1, b0, 0), new(u1, b1, 0)], knots), bound, tangent));
        }

        private void AddContact(double a, double hA, double b, double hB)
        {
            var u = first.ToU(a);
            var v = second.ToU(b);
            var point = first.Form.Spline.Evaluate(u, hA);
            var bound = Math.Max(BoundRadialPoint(first, u, hA, point), BoundRadialPoint(second, v, hB, point));
            if (bound <= tolerance && _points.All(sample => sample.Point != point))
                _points.Add(new(point, new(u, hA), new(v, hB)));
        }

        private void RequireRadialLift(double bound)
        {
            if (!(bound <= tolerance))
                throw new ArithmeticException("A radial section cannot be lifted within tolerance.");
        }

        private double ToFirstHeight(double h) => Math.FusedMultiplyAdd(_axisSign, h, _heightOffset);
        private double ToSecondHeight(double h) => _axisSign * (h - _heightOffset);
        private double ToSecondAngle(double a) => Math.FusedMultiplyAdd(_axisSign, a, _angularOffset);

        private double UnwrappedSecondOffset(ParameterInterval range)
        {
            var b = ToSecondAngle(range.Min + range.Length / 2);
            return _angularOffset + Math.Round((NormalizeSectionAngle(b) - b) / Math.Tau) * Math.Tau;
        }

        private double SecondAngle(double a, double offset) => Math.Clamp(Math.FusedMultiplyAdd(_axisSign, a, offset), 0, second.Width);

        private static bool IsAngularBoundary(PairChart chart, double angle) => chart.Width < Math.Tau &&
            (angle <= AngularRoundoff || Math.Abs(angle - chart.Width) <= AngularRoundoff);
    }

    private static double NormalizeSectionAngle(double angle) => NormalizeCircleCut(Math.IEEERemainder(angle, Math.Tau));

    private static readonly Circle3d UnitSectionCircle = new(Frame3d.Identity, 1);
}
