namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal Brep MatchSewnTrimIntervals(int firstEditedFace, CancellationToken cancellationToken, bool makePortable = false)
    {
        var sewnEdges = new HashSet<BrepEdgeId>();
        foreach (var face in _faces.AsSpan(firstEditedFace))
        foreach (var loop in face.Loops)
        foreach (var edge in GetLoop(loop).Edges)
            sewnEdges.Add(edge.Edge);
        return MatchSewnTrimIntervals(sewnEdges, cancellationToken, makePortable);
    }

    internal Brep MatchSewnTrimIntervals(HashSet<BrepEdgeId> sewnEdges, CancellationToken cancellationToken, bool makePortable)
    {
        BrepLoop[]? loops = null;
        BrepFace[]? owners = null;
        for (var i = 0; i < _loops.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var loop = _loops[i];
            BrepTrim[]? changed = null;
            for (var j = 0; j < loop.TrimCount; j++)
            {
                var trim = loop.GetTrim(j);
                if (trim.Edge is not { } edge || !sewnEdges.Contains(edge))
                    continue;
                var spatial = GetEdge(edge);
                var target = spatial.Interval;
                var curve = trim.ParameterCurve;
                var remapped = makePortable && BrepStitcher.IsNonAffineSewnTrim(curve);
                if (!remapped && curve.DomainStart == target.Min && curve.DomainEnd == target.Max)
                    continue;
                var domain = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
                ICurve3d? matching = BrepCurveGeometry.ReadExactAffineSpline(curve, domain)?.Reparameterize(target);
                if (matching is null && makePortable)
                {
                    if (owners is null)
                    {
                        owners = new BrepFace[_loops.Length];
                        foreach (var face in _faces)
                            foreach (var id in face.Loops)
                                owners[id.Index] = face;
                    }
                    matching = ProjectSewnTrimOnPlane(spatial, owners[i], cancellationToken)
                        ?? FitSewnTrim(spatial, curve, domain, owners[i].Surface, Tolerance, cancellationToken);
                }
                if (matching is null)
                    throw new ArithmeticException("The sewn trim could not be represented in its parameter chart.");
                changed ??= ReadTrims(loop);
                changed[j] = trim with { ParameterCurve = matching };
            }
            if (changed is not null)
                (loops ??= (BrepLoop[])_loops.Clone())[i] = new(changed, loop.Vertex);
        }
        return loops is null ? this : new(_vertices, _edges, loops, _faces, _shells, _regions, _authoredRadialUses,
            tolerance: Tolerance);

        static BrepTrim[] ReadTrims(BrepLoop loop)
        {
            var trims = new BrepTrim[loop.TrimCount];
            for (var i = 0; i < trims.Length; i++)
                trims[i] = loop.GetTrim(i);
            return trims;
        }
    }

    private ICurve3d? ProjectSewnTrimOnPlane(BrepEdge edge, BrepFace face, CancellationToken cancellationToken)
    {
        var plane = face.Plane ?? SurfaceParameterCurves.TryReadAffinePatch(face.Surface, relativeTolerance: 0);
        if (plane is null)
            return null;
        if (edge.Curve is Circle3d circle)
            return ProjectSewnCircleOnPlane(plane, circle, edge.Interval);
        if (BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval) is not { } spatial ||
            SurfaceParameterCurves.OnPlane(plane, spatial, edge.Interval) is not ICurve3d uv ||
            BrepCurveGeometry.ReadExactAffineSpline(uv, edge.Interval) is not { } projected)
            return null;
        return spatial.TryBoundLiftGap(projected, face.Surface, out var gap, edge.Interval, sufficientBound: Tolerance,
            cancellationToken: cancellationToken) && gap <= Tolerance ? projected : null;
    }

    private BoundedUvCurve? ProjectSewnCircleOnPlane(PlanarSurface3d plane, Circle3d circle, ParameterInterval range)
    {
        var center = SurfaceIntersections.ProjectToPlane(plane, circle.Center);
        var first = circle.Evaluate(0);
        var second = circle.Evaluate(Math.PI / 2);
        var u = SurfaceIntersections.ProjectToPlane(plane, first).OffsetFrom(center);
        var v = SurfaceIntersections.ProjectToPlane(plane, second).OffsetFrom(center);
        if (!(u.Length > 0 && double.IsFinite(u.Length)) ||
            !Frame3d.TryCreate(new(center.X, center.Y, 0), new(u.X, u.Y, 0), new(v.X, v.Y, 0), out var frame))
            return null;

        // The spatial and parameter circles use the same angle. Their lift error is an
        // affine combination of the residuals of the center and two axis points.
        var projected = new Circle3d(frame, u.Length);
        var x = projected.Evaluate(0);
        var y = projected.Evaluate(Math.PI / 2);
        var bound = 3 * SurfaceIntersections.BoundPlaneLift(plane, center, circle.Center) +
            SurfaceIntersections.BoundPlaneLift(plane, new(x.X, x.Y), first) +
            SurfaceIntersections.BoundPlaneLift(plane, new(y.X, y.Y), second);
        return bound <= Tolerance ? new(projected, range) : null;
    }
}
