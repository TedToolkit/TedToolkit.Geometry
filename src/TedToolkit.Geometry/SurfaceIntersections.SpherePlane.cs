// Adapts SolidCore's bounded sphere-plane sections and its WR-79 small-circle rule.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private static SpherePlaneIntersection IntersectSpherePlaneCore(SphereSurface3d sphere, Bounds2d sphereDomain,
        PlanarSurface3d plane, Bounds2d planeDomain, double tolerance)
    {
        var chart = new SphereSectionChart(sphere, sphereDomain);
        return IntersectSpherePlaneCore(sphere, chart, plane, planeDomain, tolerance);
    }

    private static SpherePlaneIntersection IntersectSpherePlaneCore(SphereSurface3d sphere, SphereSectionChart chart,
        PlanarSurface3d plane, Bounds2d planeDomain, double tolerance)
    {
        if (!Frame3d.TryCreate(plane.Origin, plane.AxisU, plane.AxisV, out var planeFrame))
            throw new ArithmeticException("The affine plane frame cannot be represented.");
        var normal = planeFrame.ZAxis;
        var distance = plane.Origin.OffsetFrom(sphere.Frame.Origin).Dot(normal);
        if (!double.IsFinite(distance))
            throw new ArithmeticException("The sphere's distance to the plane exceeds the finite range.");
        if (Math.Abs(distance) - sphere.Radius > tolerance)
            return new(chart.Form, [], []);
        var center = sphere.Frame.Origin.Along(normal, distance);
        var radius = Math.Abs(distance) < sphere.Radius
            ? CircularLineIntersection.HalfChordLength(sphere.Radius, Math.Abs(distance)) : 0;
        if (radius <= tolerance)
            return new(chart.Form, [], Contains(center) ? [Contact(center)] : []);
        if (!Frame3d.TryCreateFromStep(center, normal, planeFrame.XAxis, out var circleFrame))
            throw new ArithmeticException("The intersection circle frame cannot be represented.");
        var circle = new Circle3d(circleFrame, radius);
        var cuts = new List<CircleCut>();
        chart.AddBoundaryCuts(circle, cuts);
        AddPlaneCuts(cuts, circle, plane, normal, planeDomain, AngularRoundoff * sphere.Radius);
        var section = ClipCircle(circle, cuts, Contains);
        var arcs = Array.ConvertAll(section.Arcs, range => FitPlaneArc(plane, FitCircularSection(circle, range, chart, null, tolerance), tolerance));
        return new(chart.Form, arcs, Array.ConvertAll(section.Points, Contact)) { CircleSupport = circle };

        bool Contains(Point3d point)
        {
            var uv = ProjectToPlane(plane, point);
            return chart.Contains(point) && SectionContains(planeDomain.U, uv.X) && SectionContains(planeDomain.V, uv.Y);
        }

        SurfaceIntersectionSample Contact(Point3d point) =>
            new(point, chart.Coordinates(point), planeDomain.Clamp(ProjectToPlane(plane, point)));
    }

    internal static SplineSurfaceIntersection? IntersectLabeledSpherePlane(BrepFace face, PlanarSurface3d plane,
        Bounds2d planeDomain, double tolerance, bool sphereFirst)
    {
        if (face.SurfaceLabel is not SphereFaceLabel label || !(label.Radius > 0 && double.IsFinite(label.Radius)) ||
            face.ProceduralBlend is not null || face.ProceduralSweep is not null)
            return null;
        var support = face.Surface;
        if (support.DegreeU != 2 || support.DegreeV != 2 || support.ControlPointCountU != 9 ||
            support.ControlPointCountV is not (3 or 5))
            return null;
        var sphere = new SphereSurface3d(label.Frame, label.Radius);
        ReadOnlySpan<ParameterInterval> latitudeBands = support.ControlPointCountV == 5
            ? [new(-Math.PI / 2, Math.PI / 2)]
            : [new(-Math.PI / 2, 0), new(0, Math.PI / 2)];
        var destination = support.ActiveSurfaceBounds;
        var modelSize = Math.Max(label.Radius, label.Frame.Origin.MaximumMagnitude);
        var chartTolerance = Math.Min(tolerance / 16, 64 * (double.BitIncrement(1d) - 1) * modelSize);
        foreach (var latitude in latitudeBands)
        {
            var chart = new SphereSectionChart(sphere, new(new(0, Math.Tau), latitude));
            var canonical = chart.Form.Spline.Reparameterize(destination);
            if (!canonical.Weights.SequenceEqual(support.Weights) || !canonical.KnotsU.SequenceEqual(support.KnotsU) ||
                !canonical.KnotsV.SequenceEqual(support.KnotsV))
                continue;
            var gap = 0d;
            for (var i = 0; i < support.ControlPoints.Length; i++)
                gap = Math.Max(gap, support.ControlPoints[i].OffsetFrom(canonical.ControlPoints[i]).Length);
            // With the same knots and weights, the control differences bound the chart difference.
            if (!(gap <= chartTolerance))
                continue;
            var section = IntersectSpherePlaneCore(sphere, chart, plane, planeDomain, tolerance / 8);
            var chartDomain = chart.Form.Spline.ActiveSurfaceBounds;
            var curves = new SplineSurfaceIntersectionCurve[section.Arcs.Length];
            for (var i = 0; i < curves.Length; i++)
            {
                var arc = section.Arcs[i];
                var controls = arc.SphereParameters.ControlPoints.ToArray();
                for (var j = 0; j < controls.Length; j++)
                {
                    var uv = Map(controls[j].X, controls[j].Y);
                    controls[j] = new(uv.X, uv.Y, 0);
                }
                var sphereTrim = BSplineCurve.FromControlNet(arc.SphereParameters.Degree, controls,
                    arc.SphereParameters.Knots, arc.SphereParameters.Weights);
                curves[i] = sphereFirst
                    ? new(arc.Curve, sphereTrim, arc.PlaneParameters, arc.LiftDeviationBound + gap, arc.LiftDeviationBound, SplineSectionKind.Crossing)
                    : new(arc.Curve, arc.PlaneParameters, sphereTrim, arc.LiftDeviationBound, arc.LiftDeviationBound + gap, SplineSectionKind.Crossing);
            }
            var points = new SurfaceIntersectionSample[section.Points.Length];
            for (var i = 0; i < points.Length; i++)
            {
                var contact = section.Points[i];
                var uv = Map(contact.FirstParameters.X, contact.FirstParameters.Y);
                points[i] = sphereFirst ? new(contact.Point, uv, contact.SecondParameters) : new(contact.Point, contact.SecondParameters, uv);
            }
            return new(curves, points, [], [], null) { ConicSupport = section.CircleSupport };

            Point2d Map(double u, double v) => new(
                destination.U.Evaluate((u - chartDomain.Min.X) / chartDomain.Width),
                destination.V.Evaluate((v - chartDomain.Min.Y) / chartDomain.Height));
        }
        return null;
    }

    private static void AddPlaneCuts(List<CircleCut> cuts, Circle3d circle, PlanarSurface3d plane, Vector3d normal,
        Bounds2d domain, double roundoff)
    {
        if (!plane.AxisV.Cross(normal).TryNormalizeDirection(out var acrossU) ||
            !normal.Cross(plane.AxisU).TryNormalizeDirection(out var acrossV))
            throw new ArithmeticException("The planar clip axes cannot be represented.");
        AddCircleCuts(cuts, circle, new(plane.Evaluate(domain.U.Min, 0), acrossU), roundoff);
        AddCircleCuts(cuts, circle, new(plane.Evaluate(domain.U.Max, 0), acrossU), roundoff);
        AddCircleCuts(cuts, circle, new(plane.Evaluate(0, domain.V.Min), acrossV), roundoff);
        AddCircleCuts(cuts, circle, new(plane.Evaluate(0, domain.V.Max), acrossV), roundoff);
    }

    private static SpherePlaneIntersectionArc FitPlaneArc(PlanarSurface3d plane, CircularFit fit, double tolerance)
    {
        var (trim, planeBound) = ProjectSectionToPlane(plane, fit.Curve, tolerance);
        return new(fit.Curve, fit.FirstParameters, trim, Math.Max(fit.Bound, planeBound));
    }

    private static (BSplineCurve Trim, double Bound) ProjectSectionToPlane(PlanarSurface3d plane, BSplineCurve curve,
        double tolerance, Bounds2d? domain = null)
    {
        var points = curve.ControlPoints;
        var uvPoints = new Point3d[points.Length];
        var bound = 0d;
        for (var i = 0; i < uvPoints.Length; i++)
        {
            var uv = ProjectToPlane(plane, points[i]);
            if (domain is { } rectangle)
                uv = rectangle.Clamp(uv);
            uvPoints[i] = new(uv.X, uv.Y, 0);
            bound = Math.Max(bound, BoundPlaneLift(plane, uv, points[i]));
        }
        if (!(bound <= tolerance))
            throw new ArithmeticException("The affine parameter curve cannot be represented within tolerance.");
        return (new BSplineCurve(curve.Degree, uvPoints, curve.Knots, curve.Weights), bound);
    }

    internal static bool SectionContains(ParameterInterval interval, double value) =>
        double.IsFinite(value) && value >= interval.Min - AngularRoundoff * Math.Max(1, Math.Abs(value)) &&
        value <= interval.Max + AngularRoundoff * Math.Max(1, Math.Abs(value));

    internal static Point2d ProjectToPlane(PlanarSurface3d plane, Point3d point) =>
        SurfaceProjector.ProjectPlaneDisplacement(plane, point.OffsetFrom(plane.Origin)) ??
        throw new ArithmeticException("The point cannot be represented in the affine plane chart.");

    internal static double BoundPlaneLift(PlanarSurface3d plane, Point2d uv, Point3d point)
    {
        // The affine lift uses the spatial weights, so it stays in the hull of the control residuals.
        var x = (Interval)plane.Origin.X - point.X + (Interval)plane.AxisU.X * uv.X + (Interval)plane.AxisV.X * uv.Y;
        var y = (Interval)plane.Origin.Y - point.Y + (Interval)plane.AxisU.Y * uv.X + (Interval)plane.AxisV.Y * uv.Y;
        var z = (Interval)plane.Origin.Z - point.Z + (Interval)plane.AxisU.Z * uv.X + (Interval)plane.AxisV.Z * uv.Y;
        return Magnitude(x, y, z);
    }
}
