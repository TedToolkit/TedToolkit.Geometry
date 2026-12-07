namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private static bool TryChartOpenBlendPlanes(Brep body, ReadOnlySpan<BrepFaceId> affected, double tolerance, out Brep result)
    {
        result = body;
        BrepFace[]? faces = null;
        BrepLoop[]? loops = null;
        foreach (var id in affected)
        {
            var source = body.GetFace(id);
            var surface = source.Surface;
            if (AffineSurfaceChart.TryCreate(surface, out _) || !surface.IsPlanar(tolerance / 8))
                continue;
            // A taper sweep can store a flat trapezoid in a bilinear chart.
            // Its boundary can be transferred to an affine chart by exact projection.
            if (source.ProceduralBlend is not null || source.Loops.Length != 1 ||
                surface.DegreeU != 1 || surface.DegreeV != 1 ||
                surface.ControlPointCountU != 2 || surface.ControlPointCountV != 2 ||
                surface.Weights.ToArray().Distinct().Skip(1).Any())
                return false;
            var domain = surface.ActiveSurfaceBounds;
            var middle = domain.Midpoint;
            var (origin, du, dv) = surface.EvaluateWithDerivatives(middle.X, middle.Y);
            if (!Frame3d.TryCreateFromStep(origin, du.Cross(dv), du, out var frame))
                return false;
            foreach (var u in new[] { domain.U.Min, domain.U.Max })
            foreach (var v in new[] { domain.V.Min, domain.V.Max })
            {
                var (_, a, b) = surface.EvaluateWithDerivatives(u, v);
                if (!a.Cross(b).TryNormalizeDirection(out var normal) || normal.Dot(frame.ZAxis) < 1 - AngularRoundoff)
                    return false;
            }

            var loopId = source.Loops[0];
            var loop = body.GetLoop(loopId);
            if (loop.Edges.Length < 3 || loop.Edges.Length != loop.TrimCount)
                return false;
            var bounds = Bounds2d.Empty;
            var uses = loop.Edges.ToArray();
            for (var i = 0; i < uses.Length; i++)
            {
                var edge = body.GetEdge(uses[i].Edge);
                if (edge.Curve is not (BSplineCurve or HomogeneousBSplineCurve or Line3d or LineSegment3d))
                    return false;
                var curve = BrepCurveGeometry.ToBoundedSpline(edge, tolerance / 8);
                var points = new Point3d[curve.ControlPoints.Length];
                for (var j = 0; j < points.Length; j++)
                {
                    var point = frame.ToLocal(curve.ControlPoints[j]);
                    if (Math.Abs(point.Z) > tolerance / 8)
                        return false;
                    points[j] = point with { Z = 0 };
                    bounds = bounds.Include(new Point2d(point.X, point.Y));
                }
                uses[i] = uses[i] with { ParameterCurve = new BSplineCurve(curve.Degree, points, curve.Knots, curve.Weights) };
            }
            if (!(bounds.Width > 0 && bounds.Height > 0))
                return false;
            var plane = new PlanarSurface3d(frame.Origin, frame.XAxis, frame.YAxis);
            faces ??= body.Faces.ToArray();
            loops ??= body.Loops.ToArray();
            faces[id.Index] = new(plane, bounds, [loopId], source.FirstSideIsReversed, source.MassAttribute);
            loops[loopId.Index] = new(uses);
        }
        if (faces is not null)
            result = new(body.Vertices.ToArray(), body.Edges.ToArray(), loops!, faces, body.Shells.ToArray(), body.Regions.ToArray());
        return true;
    }
}
