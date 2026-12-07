// Adapts SolidCore's cone/p3.rs cylinder branch and the exact cylinder trims of WR-680.

namespace TedToolkit.Geometry;

/// <summary>A bounded cylinder section and its parameter curves on a shared interval.</summary>
/// <param name="Curve">The rational section conic or straight generator on the cylinder.</param>
/// <param name="CylinderParameters">The UV curve on the returned rational cylinder chart.</param>
/// <param name="PlaneParameters">The UV curve in the caller's affine plane chart.</param>
/// <param name="PlaneLiftDeviationBound">The enclosed model-space error of the affine plane lift.</param>
/// <param name="IsTangent">Whether the piece is a tangent generator within model tolerance.</param>
public sealed record CylinderPlaneIntersectionCurve(BSplineCurve Curve, BSplineCurve CylinderParameters,
    BSplineCurve PlaneParameters, double PlaneLiftDeviationBound, bool IsTangent);

/// <summary>The intersection of a cylindrical rectangle and an affine plane rectangle.</summary>
public sealed class CylinderPlaneIntersection
{
    private readonly CylinderPlaneIntersectionCurve[] _curves;
    private readonly SurfaceIntersectionSample[] _points;

    internal CylinderPlaneIntersection(SurfaceSplineForm cylinder,
        CylinderPlaneIntersectionCurve[] curves, SurfaceIntersectionSample[] points)
    {
        Cylinder = cylinder;
        _curves = curves;
        _points = points;
    }

    /// <summary>Gets the rational support in which the first UV coordinate pair is expressed.</summary>
    public SurfaceSplineForm Cylinder { get; }

    /// <summary>Gets crossing conics and generators and any nonzero-length tangent generator.</summary>
    public ReadOnlySpan<CylinderPlaneIntersectionCurve> Curves => _curves;

    /// <summary>Gets isolated contacts with cylinder spline coordinates and affine plane coordinates.</summary>
    public ReadOnlySpan<SurfaceIntersectionSample> Points => _points;
}

public static partial class SurfaceIntersections
{
    private const double CylinderParallelAngleTolerance = 3.6e-8;

    /// <summary>Intersects a bounded circular cylinder with a bounded affine plane.</summary>
    /// <param name="cylinder">The cylinder and its angular frame.</param>
    /// <param name="cylinderDomain">A positive angular range of at most one turn in radians and a finite increasing height range.</param>
    /// <param name="plane">The plane with its original parameter axes.</param>
    /// <param name="planeDomain">The finite positive-width rectangle in the plane's coordinates.</param>
    /// <param name="tolerance">The finite positive model-space distance for near tangency and the plane lift.</param>
    /// <returns>Clipped section conics, generators, and isolated contacts.</returns>
    /// <remarks>The rational cylinder chart starts at the input's minimum longitude, with V retaining axial height.
    /// The plane trim is obtained by affine projection. The cylinder trim uses the exact rational height graph
    /// for conics and a constant angular coordinate for generators. A seam crossing ends a conic piece.
    /// The nearly parallel branch uses generators only when the axial tilt fits the plane lift tolerance.</remarks>
    /// <exception cref="ArgumentNullException">Either surface is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A domain or the tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">The section or its projection cannot be represented within tolerance.</exception>
    public static CylinderPlaneIntersection IntersectCylinderPlane(CylinderSurface3d cylinder, Bounds2d cylinderDomain,
        PlanarSurface3d plane, Bounds2d planeDomain, double tolerance = 1e-6)
    {
        ArgumentNullException.ThrowIfNull(cylinder);
        ArgumentNullException.ThrowIfNull(plane);
        ValidateSectionTolerance(tolerance);
        if (!(cylinderDomain.Width > 0 && cylinderDomain.Width <= Math.Tau * (1 + AngularRoundoff) &&
              cylinderDomain.Height > 0 && double.IsFinite(cylinderDomain.Height)))
            throw new ArgumentOutOfRangeException(nameof(cylinderDomain));
        if (!(planeDomain.Width > 0 && double.IsFinite(planeDomain.Width) &&
              planeDomain.Height > 0 && double.IsFinite(planeDomain.Height)))
            throw new ArgumentOutOfRangeException(nameof(planeDomain));
        var inputFrame = cylinder.Frame;
        var (sine, cosine) = Math.SinCos(cylinderDomain.U.Min);
        var start = inputFrame.XAxis.Scale(cosine).Add(inputFrame.YAxis.Scale(sine));
        if (!Frame3d.TryCreateFromStep(inputFrame.Origin, inputFrame.ZAxis, start, out var frame) ||
            !plane.AxisU.TryNormalizeDirection(out var planeU) || !plane.AxisV.TryNormalizeDirection(out var planeV) ||
            !planeU.Cross(planeV).TryNormalizeDirection(out var normal))
            throw new ArithmeticException("The section frames cannot be represented.");

        var width = cylinderDomain.Width >= Math.Tau - AngularRoundoff ? Math.Tau : cylinderDomain.Width;
        var heights = cylinderDomain.V;
        var chart = SurfaceSplineForm.Create(new CylinderFaceLabel(frame, cylinder.Radius), new(new(0, width), heights));
        var curves = new List<CylinderPlaneIntersectionCurve>();
        var points = new List<SurfaceIntersectionSample>();
        var axis = frame.ZAxis;
        var heightAnchor = heights.Min + heights.Length / 2;
        var center = frame.Origin.Along(axis, heightAnchor);
        var localNormal = frame.ToLocal(normal);
        var radialDistance = plane.Origin.OffsetFrom(center).Dot(normal);
        if (!center.IsFinite || !double.IsFinite(radialDistance))
            throw new ArithmeticException("The cylinder distance to the plane cannot be represented.");

        if (Math.Abs(localNormal.Z) <= CylinderParallelAngleTolerance && Math.Abs(localNormal.Z) * heights.Length <= tolerance / 4)
            AddGenerators();
        else
            AddConics();
        return new(chart, curves.ToArray(), points.ToArray());

        void AddConics()
        {
            var radius = cylinder.Radius;
            var baseHeight = heightAnchor + radialDistance / localNormal.Z;
            var xHeight = -localNormal.X / localNormal.Z * radius;
            var yHeight = -localNormal.Y / localNormal.Z * radius;
            var extent = double.Hypot(xHeight, yHeight);
            if (!(double.IsFinite(baseHeight) && double.IsFinite(extent)))
                throw new ArithmeticException("The cylinder section height cannot be represented.");
            if (extent == 0 && Math.Abs(heights.Clamp(baseHeight) - baseHeight) <= tolerance)
                baseHeight = heights.Clamp(baseHeight);
            if ((baseHeight - heights.Max) - extent > 0 || (heights.Min - baseHeight) - extent > 0)
                return;

            var projectedCenter = ProjectToPlane(plane, frame.Origin.Along(axis, baseHeight));
            var projectionX = ProjectVector(frame.XAxis.Scale(radius).Add(axis.Scale(xHeight)));
            var projectionY = ProjectVector(frame.YAxis.Scale(radius).Add(axis.Scale(yHeight)));
            var cuts = new List<CircleCut> { new(0, true) };
            if (width < Math.Tau)
                cuts.Add(new(width, false));
            AddClipCuts(cuts, heights, baseHeight, xHeight, yHeight);
            AddClipCuts(cuts, planeDomain.U, projectedCenter.X, projectionX.X, projectionY.X);
            AddClipCuts(cuts, planeDomain.V, projectedCenter.Y, projectionX.Y, projectionY.Y);
            SnapRadialCuts(cuts, width);
            var unitCircle = new Circle3d(Frame3d.Identity, 1);
            var sections = ClipCircle(unitCircle, cuts, unit =>
                (width == Math.Tau || CircleAngle(unitCircle, unit) <= width + AngularRoundoff) &&
                SectionContains(heights, Height(unit.X, unit.Y)) &&
                SectionContains(planeDomain.U, Math.FusedMultiplyAdd(unit.X, projectionX.X, Math.FusedMultiplyAdd(unit.Y, projectionY.X, projectedCenter.X))) &&
                SectionContains(planeDomain.V, Math.FusedMultiplyAdd(unit.X, projectionX.Y, Math.FusedMultiplyAdd(unit.Y, projectionY.Y, projectedCenter.Y))));
            foreach (var range in sections.Arcs)
            {
                var interval = new ParameterInterval(SplineU(range.Min), SplineU(range.Max));
                if (!(interval.Length > 0))
                    throw new ArithmeticException("A section interval collapses in the cylinder chart.");
                var circle = chart.Spline.CreateIsoCurveAtV(heightAnchor, interval);
                var (curve, trim) = BuildCylinderConic(circle, frame, center, axis, radius, heightAnchor, Height, extent == 0);
                AddCurve(curve, trim, false);
            }
            foreach (var unit in sections.Points)
                AddPoint(SplineU(CircleAngle(unitCircle, unit)), heights.Clamp(Height(unit.X, unit.Y)));

            double Height(double x, double y) => Math.FusedMultiplyAdd(x, xHeight, Math.FusedMultiplyAdd(y, yHeight, baseHeight));
        }

        void AddGenerators()
        {
            var normalLength = double.Hypot(localNormal.X, localNormal.Y);
            var distance = radialDistance / normalLength;
            var radius = cylinder.Radius;
            if (Math.Abs(distance) - radius > tolerance)
                return;
            var halfChord = Math.Abs(distance) < radius ? CircularLineIntersection.HalfChordLength(radius, Math.Abs(distance)) : 0;
            var side = Math.Atan2(localNormal.Y, localNormal.X);
            if (Math.Abs(distance) >= radius || (radius - Math.Abs(distance) <= tolerance && halfChord <= tolerance))
            {
                AddGenerator(side + (distance < 0 ? Math.PI : 0), true);
                return;
            }
            var opening = Math.Atan2(halfChord, distance);
            AddGenerator(side - opening, false);
            AddGenerator(side + opening, false);
        }

        void AddGenerator(double angle, bool tangent)
        {
            angle = NormalizeCircleCut(angle);
            if (angle > width + AngularRoundoff)
                return;
            var u = SplineU(angle);
            if (!TryClipSectionGenerator(chart, u, plane, planeDomain, out var cut))
                return;
            var first = cut.Min;
            var last = cut.Max;
            if (first == last)
            {
                AddPoint(u, first);
                return;
            }
            var curve = chart.Spline.CreateIsoCurveAtU(u, new(first, last));
            var trim = new BSplineCurve(1, [new(u, first, 0), new(u, last, 0)], [first, first, last, last]);
            AddCurve(curve, trim, tangent);
        }

        Point2d ProjectVector(Vector3d displacement) => SurfaceProjector.ProjectPlaneDisplacement(plane, displacement) ??
            throw new ArithmeticException("The section direction cannot be represented in the plane chart.");

        double SplineU(double angle) => chart.ModeledDomain.U.Clamp(chart.ToSplineParameters(new(angle, 0)).X);

        void AddCurve(BSplineCurve curve, BSplineCurve cylinderTrim, bool tangent)
        {
            var (planeTrim, bound) = ProjectSectionToPlane(plane, curve, tolerance);
            curves.Add(new(curve, cylinderTrim, planeTrim, bound, tangent));
        }

        void AddPoint(double u, double height)
        {
            var point = chart.Spline.Evaluate(u, height);
            var uv = planeDomain.Clamp(ProjectToPlane(plane, point));
            if (!(BoundPlaneLift(plane, uv, point) <= tolerance))
                throw new ArithmeticException("The isolated contact cannot be represented within tolerance.");
            points.Add(new(point, new(u, height), uv));
        }
    }

    private static void AddClipCuts(List<CircleCut> cuts, ParameterInterval bounds,
        double constant, double cosine, double sine)
    {
        AddCircularRoots(cuts, bounds.Min - constant, cosine, sine);
        AddCircularRoots(cuts, bounds.Max - constant, cosine, sine);
    }

    private static bool TryClipSectionGenerator(SurfaceSplineForm chart, double u, PlanarSurface3d plane,
        Bounds2d bounds, out ParameterInterval cut)
    {
        var heights = chart.ModeledDomain.V;
        var start = chart.Spline.Evaluate(u, heights.Min);
        var end = chart.Spline.Evaluate(u, heights.Max);
        var uv = ProjectToPlane(plane, start);
        var step = SurfaceProjector.ProjectPlaneDisplacement(plane, end.OffsetFrom(start)) ??
            throw new ArithmeticException("The generator direction cannot be represented in the plane chart.");
        var from = 0d;
        var to = 1d;
        var inside = ClipSegmentAxis(bounds.U, uv.X, step.X, ref from, ref to) &&
            ClipSegmentAxis(bounds.V, uv.Y, step.Y, ref from, ref to);
        cut = inside ? new(heights.Evaluate(from), heights.Evaluate(to)) : default;
        return inside;
    }

    private static bool ClipSegmentAxis(ParameterInterval bounds, double origin, double step, ref double from, ref double to)
    {
        if (step == 0)
            return SectionContains(bounds, origin);
        var first = ((step > 0 ? bounds.Min : bounds.Max) - origin) / step;
        var last = ((step > 0 ? bounds.Max : bounds.Min) - origin) / step;
        from = Math.Max(from, first);
        to = Math.Min(to, last);
        return from <= to;
    }
}
