// Adapts extrusion and extruded in SolidCore's solidcore-step/src/topology/swept.rs. See NOTICE.

namespace TedToolkit.Geometry.Convert.Step;

public sealed partial class StepGeometryReader
{
    private static BSplineSurface BoundExtrudedFace(ulong id, LinearExtrusionSurface3d extrusion,
        StepFaceBounds bounds, StepFaceTopology topology, out bool changesChart, out bool flips)
    {
        var translation = extrusion.TranslationPerUnit;
        var speed = translation.Length;
        if (!translation.TryNormalizeDirection(out var axis) || !double.IsFinite(speed))
            throw new StepGeometryException(id, "The extrusion direction or speed is not representable.");
        var points = SweepBoundaryPoints(bounds, topology);
        if (points.Length == 0)
            throw new StepGeometryException(id, "An extruded face requires boundary points.");

        var trim = extrusion.Profile as StepTrimmedCurve;
        var basis = trim is null ? extrusion.Profile : SpatialBasis(trim.Basis);
        flips = trim is { SenseAgreement: false };
        changesChart = flips || basis is Circle3d or Ellipse3d or Hyperbola3d;
        var profile = basis switch
        {
            Line3d line => BoundExtrusionLine(id, line, ProjectExtrusionLine(id, line, axis, points, trim?.Interval)),
            BSplineCurve spline => trim is null ? spline : spline.Extract(trim.Interval),
            Polyline3d polyline => trim is null ? PolylineSupportSpline(id, polyline) : PolylineSupportSpline(id, polyline).Extract(trim.Interval),
            Circle3d or Ellipse3d => BoundClosedExtrusionProfile(id, basis, axis, bounds, topology, trim?.Interval),
            Parabola3d parabola => parabola.ToBSplineCurve(ProjectOpenConic(id, parabola.Frame, axis, points, trim?.Interval,
                point => point.Y * .5 / parabola.FocalDistance)),
            Hyperbola3d hyperbola => BoundHyperbolaExtrusion(id, hyperbola, ProjectOpenConic(id, hyperbola.Frame, axis,
                points, trim?.Interval, point => Math.Asinh(point.Y / hyperbola.SemiImaginaryAxis))),
            _ => throw new NotSupportedException($"STEP face #{id} uses an extrusion profile without a supported bounded spline form."),
        };
        // The axial range is bounded by the boundary stations less the projected profile control hull.
        var reference = profile.ControlPoints[0];
        var boundaryExtent = new ParameterInterval(points[0].OffsetFrom(reference).Dot(axis));
        foreach (var point in points)
            boundaryExtent = boundaryExtent.Include(point.OffsetFrom(reference).Dot(axis));
        var profileExtent = new ParameterInterval(0d);
        foreach (var point in profile.ControlPoints)
            profileExtent = profileExtent.Include(point.OffsetFrom(reference).Dot(axis));
        var minimum = boundaryExtent.Min - profileExtent.Max;
        var maximum = boundaryExtent.Max - profileExtent.Min;
        var margin = .1 * (maximum - minimum) + .001;
        var domain = new ParameterInterval((minimum - margin) / speed, (maximum + margin) / speed);
        if (!(domain.Length > 0 && double.IsFinite(domain.Length)))
            throw new StepGeometryException(id, "The axial range of the extruded face is not representable.");
        return BSplineSurface.CreateParameterizedExtrusion(profile, translation, domain);
    }

    private static BSplineCurve BoundExtrusionLine(ulong id, Line3d line, ParameterInterval interval)
    {
        var first = interval.Min;
        var last = interval.Max;
        if (!(last > first && double.IsFinite(last - first)))
            throw new StepGeometryException(id, "The projected line profile interval is not representable.");
        return new(1, [line.Evaluate(first), line.Evaluate(last)], [first, first, last, last]);
    }

    private static ParameterInterval ProjectExtrusionLine(ulong id, Line3d line, Vector3d axis, Point3d[] points,
        ParameterInterval? trim)
    {
        if (!line.Direction.TryNormalizeDirection(out var direction))
            throw new StepGeometryException(id, "The line profile has no direction.");
        var transverse = axis.Cross(direction);
        if (!(transverse.LengthSquared > 1e-12))
            throw new StepGeometryException(id, "The extrusion direction is parallel to its line profile.");
        if (trim is { } intervalFromStep)
            return intervalFromStep;
        var scale = line.Direction.Length * transverse.LengthSquared;
        var projection = transverse.Cross(axis);
        var interval = new ParameterInterval(points[0].OffsetFrom(line.Origin).Dot(projection) / scale);
        foreach (var point in points)
            interval = interval.Include(point.OffsetFrom(line.Origin).Dot(projection) / scale);
        return AddProfileMargin(interval);
    }

    internal static IEnumerable<Point3d> SampleExtrusionBoundary(SurfaceBoundaryEdge edge, bool reversed = false)
    {
        const int segments = 8;
        for (var i = 0; i <= segments; i++)
        {
            var station = reversed ? segments - i : i;
            yield return edge.Curve.Evaluate(edge.Interval.Evaluate(station / (double)segments),
                station == segments ? SplineKnotSide.Left : SplineKnotSide.Right);
        }
    }

    private static Point3d[] SweepBoundaryPoints(StepFaceBounds bounds, StepFaceTopology topology) =>
        bounds.Edges.SelectMany(loop => loop).Select(use => use.Edge).Distinct().Order()
            .SelectMany(edge => SampleExtrusionBoundary(topology.Modeled[edge]))
            .Concat(bounds.Vertices.Select(vertex => vertex.Point)).ToArray();
}
