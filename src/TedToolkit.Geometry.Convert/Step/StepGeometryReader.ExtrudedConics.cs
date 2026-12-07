// Adapts planar_param, span, and bounded in SolidCore's solidcore-step/src/topology/swept.rs. See NOTICE.

namespace TedToolkit.Geometry.Convert.Step;

public sealed partial class StepGeometryReader
{
    private static BSplineCurve BoundClosedExtrusionProfile(ulong id, ICurve3d profile, Vector3d axis,
        StepFaceBounds bounds, StepFaceTopology topology, ParameterInterval? trim)
    {
        var (frame, xRadius, yRadius) = profile is Circle3d circle
            ? (circle.Frame, circle.Radius, circle.Radius)
            : (((Ellipse3d)profile).Frame, ((Ellipse3d)profile).XRadius, ((Ellipse3d)profile).YRadius);
        var project = ExtrusionProfileProjection(id, frame, axis);
        var span = trim ?? ReadClosedProfileSpan(bounds, topology, Angle);
        return ClosedConicSpline(id, profile, span, clip: false);

        double Angle(Point3d point)
        {
            var local = project(point);
            return Math.Atan2(local.Y / yRadius, local.X / xRadius);
        }
    }

    private static BSplineCurve ClosedConicSpline(ulong id, ICurve3d profile, ParameterInterval span, bool clip)
    {
        var (form, interval) = profile is Circle3d circular
            ? ConicSplineForm.Create(circular, span.Min, span.Max)
            : ConicSplineForm.Create((Ellipse3d)profile, span.Min, span.Max);
        if (clip)
            form = form.Extract(interval);
        return form.TryToBSplineCurve(out var spline) ? spline :
            throw new StepGeometryException(id, "The swept profile has no finite spline control net.");
    }

    private static ParameterInterval ReadClosedProfileSpan(StepFaceBounds bounds, StepFaceTopology topology,
        Func<Point3d, double> parameter)
    {
        var walks = bounds.Edges.Select(Walk);
        var seam = bounds.Edges.SelectMany(loop => loop).GroupBy(use => use.Edge)
            .Where(uses => uses.Count() == 2)
            .SelectMany(uses => SampleExtrusionBoundary(topology.Modeled[uses.Key]).Select(parameter));
        return ClosedExtrusionProfileSpan(walks, seam, bounds.Vertices.Select(vertex => parameter(vertex.Point)));

        IEnumerable<double> Walk(FaceBoundaryUse[] loop)
        {
            foreach (var use in loop)
                foreach (var point in SampleExtrusionBoundary(topology.Modeled[use.Edge], use.IsReversed))
                    yield return parameter(point);
        }
    }

    internal static ParameterInterval ClosedExtrusionProfileSpan(IEnumerable<IEnumerable<double>> walks,
        IEnumerable<double> seam, IEnumerable<double> vertices)
    {
        using var seamAngles = seam.GetEnumerator();
        if (seamAngles.MoveNext())
        {
            var start = seamAngles.Current;
            var matches = true;
            while (seamAngles.MoveNext())
                matches &= Math.Abs(AngleDifference(seamAngles.Current, start)) < 1e-6;
            if (matches)
                return new(start, start + Math.Tau);
        }

        var arcs = new List<ParameterInterval>();
        foreach (var walk in walks)
        {
            using var angles = walk.GetEnumerator();
            if (!angles.MoveNext())
                continue;
            var start = angles.Current;
            var current = start;
            var span = new ParameterInterval(start);
            while (angles.MoveNext())
            {
                current += AngleDifference(angles.Current, current);
                span = span.Include(current);
            }
            if (Math.Abs(current - start) > Math.PI || span.Length >= Math.Tau)
                return new(start, start + Math.Tau);
            arcs.Add(span);
        }
        arcs.AddRange(vertices.Select(angle => new ParameterInterval(angle)));
        var middle = new AngularClearance(arcs).WidestClear(out var gap);
        var first = middle.HasValue ? middle.Value + gap * .5 : arcs[0].Min;
        if (gap < .001)
            return new(first, first + Math.Tau);
        var coverage = Math.Tau - gap;
        var margin = Math.Min(.1 * coverage + .001, .25 * gap);
        return new(first - margin, first + coverage + margin);
    }

    private static ParameterInterval ProjectOpenConic(ulong id, Frame3d frame, Vector3d axis, Point3d[] points,
        ParameterInterval? trim, Func<Point2d, double> parameter)
    {
        var project = ExtrusionProfileProjection(id, frame, axis);
        if (trim is { } intervalFromStep)
            return intervalFromStep;
        var extent = new ParameterInterval(parameter(project(points[0])));
        foreach (var point in points)
            extent = extent.Include(parameter(project(point)));
        var range = AddProfileMargin(extent);
        if (!(range.Length > 0 && double.IsFinite(range.Length)))
            throw new StepGeometryException(id, "The projected conic profile interval is not representable.");
        return range;
    }

    private static Func<Point3d, Point2d> ExtrusionProfileProjection(ulong id, Frame3d frame, Vector3d axis)
    {
        var normal = frame.ZAxis.Dot(axis);
        if (!(Math.Abs(normal) > 1e-9))
            throw new StepGeometryException(id, "The extrusion direction lies in its conic profile plane.");
        var x = frame.XAxis.Dot(axis) / normal;
        var y = frame.YAxis.Dot(axis) / normal;
        return point =>
        {
            var local = frame.ToLocal(point);
            return new(Math.FusedMultiplyAdd(-x, local.Z, local.X), Math.FusedMultiplyAdd(-y, local.Z, local.Y));
        };
    }

    private static ParameterInterval AddProfileMargin(ParameterInterval extent)
    {
        var margin = .1 * extent.Length + .001 * (1 + extent.MaximumMagnitude);
        return new(extent.Min - margin, extent.Max + margin);
    }

    private static BSplineCurve BoundHyperbolaExtrusion(ulong id, Hyperbola3d hyperbola, ParameterInterval interval)
    {
        if (interval.Length > MaximumOpenConicSpan)
            throw new NotSupportedException($"STEP face #{id} spans more than {MaximumOpenConicSpan} hyperbola parameter units.");
        return HyperbolaSpline(hyperbola, interval);
    }
}
