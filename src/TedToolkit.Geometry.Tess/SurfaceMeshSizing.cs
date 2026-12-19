// Adapts the extent and face size rules in SolidCore's solidcore-tess/src/mesher/size.rs. See NOTICE.

namespace TedToolkit.Geometry.Tess;

internal static class SurfaceMeshSizing
{
    private const double BodySideFraction = .2;
    private const double CurvatureAspect = 2;
    private const double MinimumSideFraction = .25;
    private const int CurvatureSamples = 9;
    private const double MinimumRawNormalLength = 1e-9;
    private const double FlatControlNetFraction = 1e-9;

    internal static bool UsesBodyExtent(BrepTessellationOptions options) =>
        options.UseFaceSizing || options.MaximumEdgeLengthAt is not null && options.MaximumEdgeLength is null;

    internal static MeshSizes Measure(Brep body, BrepTessellationOptions options, IReadOnlySet<int>? unavailableEdges = null,
        IReadOnlySet<int>? unavailableFaces = null, IReadOnlyDictionary<int, Point3d[]>? edgeExtentProbes = null)
    {
        var local = options.MaximumEdgeLengthAt is not null;
        var extent = UsesBodyExtent(options) ? Extent(body, unavailableEdges, edgeExtentProbes) : 0;
        var bodyLimit = extent > 0 && double.IsFinite(extent)
            ? Math.Max(BodySideFraction * extent, options.ChordTolerance)
            : double.PositiveInfinity;
        var maximum = options.MaximumEdgeLength ?? (local || options.UseQualityMeshSizing ? bodyLimit : double.PositiveInfinity);
        var limits = new double[body.Edges.Length];
        var faces = new FaceSize[body.Faces.Length];
        var degree = options.MaximumPlanningDegreeOfParallelism;
        if (degree > 1 && faces.Length > 1)
            Parallel.For(0, faces.Length, new ParallelOptions { MaxDegreeOfParallelism = degree }, MeasureAt);
        else
            for (var i = 0; i < faces.Length; i++)
                MeasureAt(i);

        for (var i = 0; i < faces.Length; i++)
        {
            if (unavailableFaces?.Contains(i) == true)
                continue;
            var face = body.GetFace(new(i));
            var size = faces[i].MaximumLength;
            foreach (var loop in face.Loops)
                foreach (var use in body.GetLoop(loop).Edges)
                {
                    ref var current = ref limits[use.Edge.Index];
                    current = current == 0 ? size : Math.Min(current, size);
                }
        }

        for (var i = 0; i < limits.Length; i++)
            if (limits[i] == 0)
                limits[i] = options.UseQualityMeshSizing ? bodyLimit : Math.Min(bodyLimit, maximum);
        return new(limits, faces);

        void MeasureAt(int i)
        {
            if (unavailableFaces?.Contains(i) == true)
                return;
            var face = body.GetFace(new(i));
            if (options.CompactPlanarFaces && face.Plane is { } compactPlane)
            {
                // The native quality side is a face target and compact planes do not request it.
                // An explicit adaptive edge bound still applies independently of the face fill.
                var edgeLimit = options.UseQualityMeshSizing ? double.PositiveInfinity :
                    options.MaximumEdgeLength ?? double.PositiveInfinity;
                faces[i] = new(edgeLimit, new(compactPlane.AxisU.Length, compactPlane.AxisV.Length));
                return;
            }

            var planar = options.UseFaceSizing ? IsFlatForSizing(face) : IsPlanar(face);
            var (curvature, speed) = planar switch
            {
                false => MeasureFace(face.Surface, options.UseFaceSizing),
                true when options.MinimumTriangleAngleRadians is null &&
                    !(options.UsesFaceRefinement && double.IsFinite(maximum)) => (0, new Vector2d(1, 1)),
                true when face.Plane is { } plane => (0, new Vector2d(plane.AxisU.Length, plane.AxisV.Length)),
                _ => MeasureFace(face.Surface, measureCurvature: false),
            };
            var size = options.UseFaceSizing && !planar
                ? Math.Min(SizeForCurvature(curvature, bodyLimit, options), maximum)
                : maximum;
            faces[i] = new(size, speed);
        }
    }

    internal static bool IsPlanar(BrepFace face) => face.Plane is not null || face.Surface.IsPlanar();

    private static bool IsFlatForSizing(BrepFace face)
    {
        if (face.Plane is not null)
            return true;

        // The native classifier sees the full net and resolves tied maxima in U-fastest order.
        // Managed control points are Cartesian with positive weights and store V fastest.
        var form = face.NurbsForm;
        var controls = form.ControlPoints;
        var countU = form.ControlPointCountU;
        var countV = form.ControlPointCountV;
        var anchor = controls[0];
        var radius = 0d;
        var baseline = default(Vector3d);
        for (var v = 0; v < countV; v++)
            for (var u = 0; u < countU; u++)
            {
                var offset = controls[u * countV + v].OffsetFrom(anchor);
                var distance = Math.Sqrt(offset.LengthSquared);
                if (!double.IsFinite(distance))
                    return false;
                if (distance >= radius)
                    (radius, baseline) = (distance, offset);
            }
        if (radius == 0)
            return false;

        var widest = 0d;
        var normal = default(Vector3d);
        for (var v = 0; v < countV; v++)
            for (var u = 0; u < countU; u++)
            {
                var candidate = baseline.Cross(controls[u * countV + v].OffsetFrom(anchor));
                var length = Math.Sqrt(candidate.LengthSquared);
                if (!double.IsFinite(length))
                    return false;
                if (length >= widest)
                    (widest, normal) = (length, candidate);
            }
        if (widest <= MinimumRawNormalLength)
            return false;

        normal = normal.Divide(widest);
        var allowance = FlatControlNetFraction * radius;
        foreach (var control in controls[1..])
            if (!(Math.Abs(control.OffsetFrom(anchor).Dot(normal)) <= allowance))
                return false;
        return true;
    }

    internal static double Local(double baseline, Func<Point3d, double>? field, Point3d position)
    {
        var value = field?.Invoke(position);
        return value is double length && length > 0 && double.IsFinite(length) ? Math.Min(baseline, length) : baseline;
    }

    internal static Vector2d Fastest(BSplineSurface surface, List<Point2d> boundary, Vector2d mean)
    {
        var domain = surface.ActiveSurfaceBounds;
        var minU = domain.U.Clamp(boundary.Min(p => p.X));
        var minV = domain.V.Clamp(boundary.Min(p => p.Y));
        var maxU = domain.U.Clamp(boundary.Max(p => p.X));
        var maxV = domain.V.Clamp(boundary.Max(p => p.Y));
        var fastU = mean.X;
        var fastV = mean.Y;
        for (var i = 0; i < CurvatureSamples; i++)
            for (var j = 0; j < CurvatureSamples; j++)
            {
                var u = double.Lerp(minU, maxU, (i + .5) / CurvatureSamples);
                var v = double.Lerp(minV, maxV, (j + .5) / CurvatureSamples);
                try
                {
                    var (_, du, dv) = surface.EvaluateWithDerivatives(u, v);
                    var lengthU = du.Length;
                    var lengthV = dv.Length;
                    if (double.IsFinite(lengthU))
                        fastU = Math.Max(fastU, lengthU);
                    if (double.IsFinite(lengthV))
                        fastV = Math.Max(fastV, lengthV);
                }
                catch (ArithmeticException)
                {
                    // Keep the valid speeds. Mesh evaluation still checks each retained point.
                }
            }
        return new(fastU, fastV);
    }

    private static double Extent(Brep body, IReadOnlySet<int>? unavailableEdges, IReadOnlyDictionary<int, Point3d[]>? edgeExtentProbes)
    {
        var points = new List<Point3d>(body.Vertices.Length);
        foreach (var vertex in body.Vertices)
            points.Add(vertex.Point);
        for (var i = 0; i < body.Edges.Length; i++)
        {
            if (unavailableEdges?.Contains(i) == true)
            {
                if (edgeExtentProbes is not null && edgeExtentProbes.TryGetValue(i, out var probes))
                    points.AddRange(probes);
                continue;
            }
            var edge = body.Edges[i];
            for (var quarter = 1; quarter <= 3; quarter++)
            {
                try
                {
                    var point = edge.Curve.Evaluate(edge.Interval.Evaluate(quarter * .25));
                    if (point.IsFinite)
                        points.Add(point);
                }
                catch (ArithmeticException)
                {
                    // The extent can use the other samples. Sampling the failing edge still reports the error.
                }
            }
        }
        if (points.Count == 0)
            return 0;

        var origin = points[0];
        var scale = 0d;
        foreach (var point in points)
            scale = Math.Max(scale, point.OffsetFrom(origin).MaximumMagnitude);
        if (scale == 0 || !double.IsFinite(scale))
            return scale;

        // Accumulate offsets at a common scale. This leaves the extent unchanged by a translation.
        var total = default(Vector3d);
        foreach (var point in points)
            total = total.Add(point.OffsetFrom(origin).Divide(scale));
        var center = total.Divide(points.Count);
        var radius = 0d;
        foreach (var point in points)
            radius = Math.Max(radius, point.OffsetFrom(origin).Divide(scale).Subtract(center).Length);
        return (2 * radius) * scale;
    }

    internal static (double Curvature, Vector2d Speed) MeasureFace(BSplineSurface surface, bool measureCurvature)
    {
        var domain = surface.ActiveSurfaceBounds;
        var stepU = domain.Width * .001;
        var stepV = domain.Height * .001;
        var curvature = 0d;
        var meanU = 0d;
        var meanV = 0d;
        var count = 0;
        for (var i = 0; i < CurvatureSamples; i++)
            for (var j = 0; j < CurvatureSamples; j++)
            {
                var u = domain.Min.X + domain.Width * ((i + .5) / CurvatureSamples);
                var v = domain.Min.Y + domain.Height * ((j + .5) / CurvatureSamples);
                if (!TryEvaluateNormal(surface, u, v, out var p, out var n, out var speed))
                    continue;
                count++;
                meanU += (speed.X - meanU) / count;
                meanV += (speed.Y - meanV) / count;
                if (measureCurvature)
                {
                    Measure(Math.Min(u + stepU, domain.Max.X), v, p, n);
                    Measure(u, Math.Min(v + stepV, domain.Max.Y), p, n);
                }
            }
        return (curvature, new(ValidSpeed(meanU), ValidSpeed(meanV)));

        void Measure(double u, double v, Point3d p, Vector3d normal)
        {
            if (!TryEvaluateNormal(surface, u, v, out var other, out var next, out _))
                return;
            var distance = other.OffsetFrom(p).Length;
            if (distance > 0)
                curvature = Math.Max(curvature, next.Subtract(normal).Length / distance);
        }

        static double ValidSpeed(double value) => double.IsFinite(value) && value > 0 ? value : 1;
    }

    private static bool TryEvaluateNormal(BSplineSurface surface, double u, double v, out Point3d point, out Vector3d normal,
        out Vector2d speed)
    {
        point = default;
        normal = default;
        speed = default;
        try
        {
            var (p, du, dv) = surface.EvaluateWithDerivatives(u, v);
            // SolidCore sizes a face only from probes with a resolvable raw partial cross product.
            var cross = du.Cross(dv);
            var length = Math.Sqrt(cross.LengthSquared);
            if (!p.IsFinite || !(length > MinimumRawNormalLength && double.IsFinite(length)))
                return false;

            point = p;
            normal = cross.Divide(length);
            speed = new(du.Length, dv.Length);
            return true;
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    internal static bool TryNormal(Vector3d du, Vector3d dv, out Vector3d normal)
    {
        normal = default;
        return du.TryNormalizeDirection(out var a) && dv.TryNormalizeDirection(out var b) && a.Cross(b).TryNormalizeDirection(out normal);
    }

    private static double SizeForCurvature(double curvature, double bodyLimit, BrepTessellationOptions options)
    {
        if (!(curvature > 0 && double.IsFinite(curvature)))
            return bodyLimit;
        var radius = 1 / curvature;
        var target = Math.Sqrt(8) * (Math.Sqrt(radius) * Math.Sqrt(options.ChordTolerance));
        if (options.FacetAngleRadians is double angle)
        {
            var halfSag = Math.Sin(.25 * angle);
            if (radius * (2 * halfSag * halfSag) > options.ChordTolerance * .001)
                target = Math.Min(target, radius * angle);
        }
        return Math.Max(options.ChordTolerance,
            Math.Min(bodyLimit, Math.Max(CurvatureAspect * target, bodyLimit * MinimumSideFraction)));
    }

    internal sealed record MeshSizes(double[] Edges, FaceSize[] Faces);
    internal readonly record struct FaceSize(double MaximumLength, Vector2d MeanSpeed);
}
