// Adapts the analytic classes and tangent generator rule in SolidCore's surface/cone/p3.rs.

namespace TedToolkit.Geometry;

/// <summary>A bounded conical section and its parameter curves on a shared interval.</summary>
/// <param name="Curve">The rational section conic or generator on the cone.</param>
/// <param name="ConeParameters">The UV curve on the returned rational cone chart.</param>
/// <param name="PlaneParameters">The UV curve in the supplied affine plane chart.</param>
/// <param name="PlaneLiftDeviationBound">The enclosed model-space error of the affine plane lift.</param>
/// <param name="IsTangent">Whether the plane is tangent along this generator within tolerance.</param>
public sealed record ConePlaneIntersectionCurve(BSplineCurve Curve, BSplineCurve ConeParameters,
    BSplineCurve PlaneParameters, double PlaneLiftDeviationBound, bool IsTangent);

/// <summary>The intersection of a bounded conical nappe and an affine plane rectangle.</summary>
public sealed class ConePlaneIntersection
{
    private readonly ConePlaneIntersectionCurve[] _curves;
    private readonly SurfaceIntersectionSample[] _points;

    internal ConePlaneIntersection(SurfaceSplineForm cone,
        ConePlaneIntersectionCurve[] curves, SurfaceIntersectionSample[] points)
    {
        Cone = cone;
        _curves = curves;
        _points = points;
    }

    /// <summary>Gets the rational chart in which the first UV coordinates are expressed.</summary>
    public SurfaceSplineForm Cone { get; }

    /// <summary>Gets the bounded conics and generators.</summary>
    public ReadOnlySpan<ConePlaneIntersectionCurve> Curves => _curves;

    /// <summary>Gets isolated contacts, including an apex when it lies off all retained generators.</summary>
    public ReadOnlySpan<SurfaceIntersectionSample> Points => _points;
}

public static partial class SurfaceIntersections
{
    /// <summary>Intersects a finite rectangle on one conical nappe with a finite rectangle on a plane.</summary>
    /// <param name="cone">The cone and its angular frame.</param>
    /// <param name="coneDomain">An increasing angular interval of at most one turn in radians and a finite height interval with nonnegative radii.</param>
    /// <param name="plane">The plane with its affine parameter axes.</param>
    /// <param name="planeDomain">The rectangle in the supplied plane coordinates.</param>
    /// <param name="tolerance">The finite positive model distance for near tangency and the affine plane lift.</param>
    /// <returns>Clipped conics, generators, and isolated contacts.</returns>
    /// <remarks>The cone chart starts at the minimum input longitude and retains heights along its V axis.
    /// Ellipses, parabolas, and hyperbolas use the same rational angular parameter as the cone.
    /// A seam ends a piece. A plane through the apex can give generators or an isolated point.</remarks>
    /// <exception cref="ArgumentNullException">Either support is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A rectangle or the tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">The section or its plane lift cannot be represented within tolerance.</exception>
    public static ConePlaneIntersection IntersectConePlane(ConeSurface3d cone, Bounds2d coneDomain,
        PlanarSurface3d plane, Bounds2d planeDomain, double tolerance = 1e-6)
    {
        ArgumentNullException.ThrowIfNull(cone);
        ArgumentNullException.ThrowIfNull(plane);
        ValidateSectionTolerance(tolerance);
        var slope = Math.Tan(cone.HalfAngleRadians);
        var heights = coneDomain.V;
        var lowRadius = cone.RadiusAtOrigin + slope * heights.Min;
        var highRadius = cone.RadiusAtOrigin + slope * heights.Max;
        if (!(coneDomain.Width > 0 && coneDomain.Width <= Math.Tau * (1 + AngularRoundoff) &&
              coneDomain.Height > 0 && double.IsFinite(coneDomain.Height) &&
              lowRadius >= 0 && highRadius >= 0 && double.IsFinite(Math.Max(lowRadius, highRadius))))
            throw new ArgumentOutOfRangeException(nameof(coneDomain));
        if (!(planeDomain.Width > 0 && double.IsFinite(planeDomain.Width) &&
              planeDomain.Height > 0 && double.IsFinite(planeDomain.Height)))
            throw new ArgumentOutOfRangeException(nameof(planeDomain));

        var inputFrame = cone.Frame;
        var (sine, cosine) = Math.SinCos(coneDomain.U.Min);
        var start = inputFrame.XAxis.Scale(cosine).Add(inputFrame.YAxis.Scale(sine));
        if (!Frame3d.TryCreateFromStep(inputFrame.Origin, inputFrame.ZAxis, start, out var frame) ||
            !plane.AxisU.TryNormalizeDirection(out var planeU) || !plane.AxisV.TryNormalizeDirection(out var planeV) ||
            !planeU.Cross(planeV).TryNormalizeDirection(out var normal))
            throw new ArithmeticException("The section frames cannot be represented.");

        var width = coneDomain.Width >= Math.Tau - AngularRoundoff ? Math.Tau : coneDomain.Width;
        var chart = SurfaceSplineForm.Create(new ConeFaceLabel(frame, cone.RadiusAtOrigin, cone.HalfAngleRadians),
            new(new(0, width), heights));
        var curves = new List<ConePlaneIntersectionCurve>();
        var points = new List<SurfaceIntersectionSample>();
        var axis = frame.ZAxis;
        var local = frame.ToLocal(normal);
        var anchor = heights.Min + heights.Length / 2;
        var center = frame.Origin.Along(axis, anchor);
        var radius = cone.RadiusAtOrigin + slope * anchor;
        var relativeHeights = new ParameterInterval(heights.Min - anchor, heights.Max - anchor);
        var offset = plane.Origin.OffsetFrom(center).Dot(normal);
        if (!double.IsFinite(offset))
            throw new ArithmeticException("The cone offset from the plane cannot be represented.");
        var tilt = double.Hypot(local.X, local.Y);
        if (tilt == 0)
        {
            var station = relativeHeights.Clamp(offset / local.Z);
            if (Math.Abs(station * local.Z - offset) <= tolerance)
                offset = station * local.Z;
        }

        // In the cone's meridian, h = (offset - radius * C) / (normal.Z + slope * C)
        // where C is the dot product of the radial direction and the transverse normal.
        var denominator = new SectionHarmonic(local.Z, slope * local.X, slope * local.Y);
        var heightNumerator = new SectionHarmonic(offset, -radius * local.X, -radius * local.Y);
        var radialNumerator = Math.FusedMultiplyAdd(slope, offset, radius * local.Z);
        if (!double.IsFinite(radialNumerator))
            throw new ArithmeticException("The conic homogeneous scale cannot be represented.");
        var apexHeight = -cone.RadiusAtOrigin / slope;
        var apexRoundoff = AngularRoundoff * Math.Abs(radius * local.Z) + AngularRoundoff * Math.Abs(slope * offset);
        var apexOnPlane = Math.Abs(radialNumerator) <= Math.Min(apexRoundoff, Math.Abs(slope) * tolerance / 8);
        if (apexOnPlane)
            AddApexSection();
        else if (!TryAddTangentGenerator())
            AddConics();
        return new(chart, curves.ToArray(), points.ToArray());

        void AddApexSection()
        {
            if (!TryAddTangentGenerator())
            {
                var roots = new List<CircleCut>();
                AddCircularRoots(roots, -denominator.Constant, denominator.Cosine, denominator.Sine);
                var angles = SortCircleCuts(roots);
                foreach (var angle in angles)
                    if (angle.Angle <= width + AngularRoundoff)
                        AddGenerator(ToU(angle.Angle), angles.Length == 1);
            }
            if (heights.Min <= apexHeight && apexHeight <= heights.Max &&
                !curves.Any(curve => curve.Curve.DomainStart <= apexHeight && apexHeight <= curve.Curve.DomainEnd))
                AddPoint(chart.ModeledDomain.U.Min, apexHeight);
        }

        bool TryAddTangentGenerator()
        {
            if (tilt == 0 || Math.Abs(local.Z) > Math.Abs(slope) * tilt + CylinderParallelAngleTolerance)
                return false;
            var phase = Math.Atan2(local.Y, local.X);
            return TrySide(NormalizeCircleCut(phase), tilt) || TrySide(NormalizeCircleCut(phase + Math.PI), -tilt);

            bool TrySide(double angle, double lean)
            {
                if (angle > width + AngularRoundoff)
                    return false;
                var along = Math.FusedMultiplyAdd(slope, lean, local.Z);
                var atAnchor = Math.FusedMultiplyAdd(radius, lean, -offset);
                var widest = Math.Max(lowRadius, highRadius);
                if (!Held(relativeHeights.Min) || !Held(relativeHeights.Max))
                    return false;
                AddGenerator(ToU(angle), true);
                return true;

                bool Held(double h)
                {
                    var outward = Math.FusedMultiplyAdd(along, h, atAnchor) * Math.Sign(lean);
                    return outward <= 0 ? -outward <= tolerance :
                        outward <= tolerance && Math.Sqrt(widest) * Math.Sqrt(2 * (outward / tilt)) <= tolerance;
                }
            }
        }

        void AddConics()
        {
            var unitCircle = new Circle3d(Frame3d.Identity, 1);
            var cuts = new List<CircleCut> { new(0, true) };
            if (width < Math.Tau)
                cuts.Add(new(width, false));
            AddCircularRoots(cuts, -denominator.Constant, denominator.Cosine, denominator.Sine, splitChart: true);
            AddRationalClipCuts(cuts, relativeHeights, heightNumerator, denominator);
            var projected = ProjectToPlane(plane, center);
            var projAxis = ProjectDirection(axis);
            var projX = ProjectDirection(frame.XAxis);
            var projY = ProjectDirection(frame.YAxis);
            var pu = ProjectedNumerator(projected.X, projAxis.X, projX.X, projY.X);
            var pv = ProjectedNumerator(projected.Y, projAxis.Y, projX.Y, projY.Y);
            AddRationalClipCuts(cuts, planeDomain.U, pu, denominator);
            AddRationalClipCuts(cuts, planeDomain.V, pv, denominator);
            SnapRadialCuts(cuts, width);
            var sections = ClipCircle(unitCircle, cuts, Inside);
            if (sections.Arcs.Length != 0)
            {
                if (!ConicSplineForm.CreateUnitQuarterArcs(0, 4).TryToBSplineCurve(out var fullRing))
                    throw new ArithmeticException("The unit ring cannot be represented.");
                foreach (var angleRange in sections.Arcs)
                {
                    var interval = new ParameterInterval(ToU(angleRange.Min), ToU(angleRange.Max));
                    if (!(interval.Length > 0))
                        throw new ArithmeticException("The conic interval collapses in the cone chart.");
                    var (spatial, trim) = BuildConeConic(fullRing.Extract(interval), frame, center, anchor,
                        denominator, heightNumerator, radialNumerator);
                    AddCurve(spatial, trim, false);
                }
            }
            foreach (var unit in sections.Points)
                AddPoint(ToU(CircleAngle(unitCircle, unit)), heights.Clamp(anchor + heightNumerator.At(unit) / denominator.At(unit)));

            bool Inside(Point3d unit)
            {
                var d = denominator.At(unit);
                return d != 0 && (width == Math.Tau || CircleAngle(unitCircle, unit) <= width + AngularRoundoff) &&
                    SectionContains(relativeHeights, heightNumerator.At(unit) / d) &&
                    SectionContains(planeDomain.U, pu.At(unit) / d) && SectionContains(planeDomain.V, pv.At(unit) / d);
            }

            SectionHarmonic ProjectedNumerator(double origin, double vertical, double x, double y) => new(
                Math.FusedMultiplyAdd(origin, denominator.Constant, vertical * heightNumerator.Constant),
                Math.FusedMultiplyAdd(origin, denominator.Cosine, Math.FusedMultiplyAdd(vertical, heightNumerator.Cosine, x * radialNumerator)),
                Math.FusedMultiplyAdd(origin, denominator.Sine, Math.FusedMultiplyAdd(vertical, heightNumerator.Sine, y * radialNumerator)));

            Point2d ProjectDirection(Vector3d direction) => SurfaceProjector.ProjectPlaneDisplacement(plane, direction) ??
                throw new ArithmeticException("The cone direction cannot be represented in the plane chart.");
        }

        double ToU(double angle) => chart.ModeledDomain.U.Clamp(chart.ToSplineParameters(new(angle, 0)).X);

        void AddGenerator(double u, bool tangent)
        {
            if (!TryClipSectionGenerator(chart, u, plane, planeDomain, out var cut))
                return;
            if (cut.Length == 0)
            {
                AddPoint(u, cut.Min);
                return;
            }
            var curve = chart.Spline.CreateIsoCurveAtU(u, cut);
            var trim = new BSplineCurve(1, [new(u, cut.Min, 0), new(u, cut.Max, 0)], [cut.Min, cut.Min, cut.Max, cut.Max]);
            AddCurve(curve, trim, tangent);
        }

        void AddCurve(BSplineCurve spatial, BSplineCurve trim, bool tangent)
        {
            var (planeTrim, bound) = ProjectSectionToPlane(plane, spatial, tolerance);
            curves.Add(new(spatial, trim, planeTrim, bound, tangent));
        }

        void AddPoint(double u, double h)
        {
            var point = chart.Spline.Evaluate(u, h);
            var uv = ProjectToPlane(plane, point);
            if (!SectionContains(planeDomain.U, uv.X) || !SectionContains(planeDomain.V, uv.Y) ||
                points.Any(candidate => candidate.Point == point))
                return;
            uv = planeDomain.Clamp(uv);
            if (!(BoundPlaneLift(plane, uv, point) <= tolerance))
                throw new ArithmeticException("The isolated contact cannot be represented within tolerance.");
            points.Add(new(point, new(u, h), uv));
        }
    }

    private readonly record struct SectionHarmonic(double Constant, double Cosine, double Sine)
    {
        public double At(Point3d point) => Math.FusedMultiplyAdd(Cosine, point.X, Math.FusedMultiplyAdd(Sine, point.Y, Constant));

        public SectionHarmonic MinusScaled(SectionHarmonic other, double scale) => new(
            Math.FusedMultiplyAdd(-scale, other.Constant, Constant),
            Math.FusedMultiplyAdd(-scale, other.Cosine, Cosine),
            Math.FusedMultiplyAdd(-scale, other.Sine, Sine));
    }

    private static void AddRationalClipCuts(List<CircleCut> cuts, ParameterInterval bounds,
        SectionHarmonic numerator, SectionHarmonic denominator)
    {
        var lo = numerator.MinusScaled(denominator, bounds.Min);
        var hi = numerator.MinusScaled(denominator, bounds.Max);
        AddCircularRoots(cuts, -lo.Constant, lo.Cosine, lo.Sine);
        AddCircularRoots(cuts, -hi.Constant, hi.Cosine, hi.Sine);
    }
}
