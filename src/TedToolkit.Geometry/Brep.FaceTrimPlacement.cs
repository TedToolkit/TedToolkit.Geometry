namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private static CurveOnSurface? ReadCutterTrace(BrepFace face, ICurve3d cutter, BSplineCurve spatial,
        double tolerance, CancellationToken cancellationToken)
    {
        var range = new ParameterInterval(spatial.DomainStart, spatial.DomainEnd);
        if (cutter is CurveOnSurface authored && ReferenceEquals(authored.Surface, face.Surface) &&
            range.HasSameBounds(authored.DomainStart, authored.DomainEnd))
            return authored;

        var plane = face.Plane ?? SurfaceParameterCurves.TryReadAffinePatch(face.Surface, relativeTolerance: 0);
        if (plane is not null)
            return ReadAffineFaceTrace(face.Surface, plane, spatial, range, tolerance, requireTangency: false, cancellationToken);

        if (SurfaceParameterCurves.TryRecoverExact(face.Surface, new(spatial, range), out var recovered,
                Math.Min(tolerance, SurfaceParameterCurves.MaximumTolerance), face.ModeledDomain) && recovered is ICurve3d uv)
            return new(face.Surface, BrepCurveGeometry.ToBoundedSpline(uv, range, tolerance));

        return ReadCoincidentProjections(face.Surface, spatial, range, tolerance, requireTangency: false, cancellationToken)
            .FirstOrDefault();
    }

    private (Brep Body, BrepEdgeId Edge, BrepFaceId? NewFace)? InstallTrimSection(BrepFaceId face, BSplineCurve spatial,
        CurveOnSurface trace, BrepFaceCurveInterval part, double tolerance, CancellationToken cancellationToken,
        bool preserveOpenSelfCrossings = false, bool nativeSweepGuideOrder = false)
    {
        var first = part.Start.Classification;
        var last = part.End.Classification;
        var range = part.Parameters;
        var point = spatial.Evaluate(range.Min);
        var endPoint = spatial.Evaluate(range.Max, SplineKnotSide.Left);
        Brep prepared;
        BrepVertexId from;
        BrepVertexId to;
        if (first.Location == BrepFacePointLocation.Interior && last.Location == BrepFacePointLocation.Interior)
        {
            var a = part.Start.SurfaceParameters;
            var b = part.End.SurfaceParameters;
            var resolution = FaceUvRegion.ReadResolution(trace.SurfaceDomain);
            if (double.Hypot(a.X - b.X, a.Y - b.Y) > resolution || point.OffsetFrom(endPoint).Length > tolerance)
                return null;
            var anchor = trace.Evaluate(range.Min);
            from = to = new(_vertices.Length);
            prepared = WithFaceVertexLoops([(face, new(anchor) { Tolerance = point.OffsetFrom(anchor).Length })], cancellationToken);
        }
        else
        {
            if (first.Edge is null && first.Vertex is null || last.Edge is null && last.Vertex is null)
                return null;
            var vertices = new List<BrepVertex>(_vertices);
            var cuts = new Dictionary<BrepEdgeId, List<(double Parameter, BrepVertexId Vertex)>>();
            from = PlaceTrimContact(first, trace.Evaluate(range.Min), tolerance, vertices, cuts);
            to = PlaceTrimContact(last, trace.Evaluate(range.Max, SplineKnotSide.Left), tolerance, vertices, cuts);
            if (from == to && !AreOppositePeriodicTrimEnds(trace.Surface, part.Start.SurfaceParameters, part.End.SurfaceParameters))
                return null;
            foreach (var sites in cuts.Values)
                sites.Sort(static (a, b) => a.Parameter.CompareTo(b.Parameter));
            prepared = ApplyBoundarySplits(vertices.ToArray(), cuts, cancellationToken, preserveMatchedTrimParameters: true,
                trimContactTolerance: tolerance).Body;
        }

        prepared = prepared.SplitSingularTrimAtSectionEndpoint(face, from, part.Start.SurfaceParameters, cancellationToken);
        prepared = prepared.SplitSingularTrimAtSectionEndpoint(face, to, part.End.SurfaceParameters, cancellationToken);
        return prepared.InsertFaceSection(face, new(spatial, range, from, to) { Tolerance = tolerance },
            trace.ParameterCurve, tolerance, cancellationToken, preserveOpenSelfCrossings,
            nativeSweepGuideOrder: nativeSweepGuideOrder);
    }

    private BrepVertexId PlaceTrimContact(BrepFaceUvClassification location, Point3d contact, double tolerance,
        List<BrepVertex> vertices, Dictionary<BrepEdgeId, List<(double Parameter, BrepVertexId Vertex)>> cuts)
    {
        if (location.Vertex is { } existing)
            return existing;
        var edgeId = location.Edge!.Value;
        var edge = GetEdge(edgeId);
        var search = new CurvePointSearchOptions(CurvePointQuery.Intersect, Math.Max(edge.Tolerance, tolerance), SingleResult: true);
        var hits = BrepCurveGeometry.SolvePoint(edge, contact, search);
        if (hits.Length == 0)
            throw new ArithmeticException("The trim contact could not be located on its spatial edge.");
        var parameter = hits[0].Parameters.Min;
        if (!(edge.Interval.Min < parameter && parameter < edge.Interval.Max))
            throw new ArithmeticException("An interior trim contact resolved to a spatial edge endpoint.");
        if (!cuts.TryGetValue(edgeId, out var splits))
            cuts.Add(edgeId, splits = []);
        var resolution = 64 * (double.BitIncrement(1d) - 1) * Math.Max(edge.Interval.Length, edge.Interval.MaximumMagnitude);
        foreach (var split in splits)
            if (Math.Abs(split.Parameter - parameter) <= resolution &&
                vertices[split.Vertex.Index].Point.OffsetFrom(contact).Length <= Math.Max(edge.Tolerance, tolerance))
                return split.Vertex;
        var vertex = new BrepVertexId(vertices.Count);
        var position = edge.Curve.Evaluate(parameter);
        vertices.Add(new(position) { Tolerance = Math.Max(edge.Tolerance, position.OffsetFrom(contact).Length) });
        splits.Add((parameter, vertex));
        return vertex;
    }

    private Brep SplitSingularTrimAtSectionEndpoint(BrepFaceId face, BrepVertexId vertex, Point2d uv,
        CancellationToken cancellationToken)
    {
        var support = GetFace(face);
        var resolution = 8 * FaceUvRegion.ReadResolution(support.Surface.ActiveSurfaceBounds);
        var target = new Point3d(uv.X, uv.Y, 0);
        foreach (var loopId in support.Loops)
        {
            var loop = GetLoop(loopId);
            for (var i = 0; i < loop.TrimCount; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var trim = loop.GetTrim(i);
                if (trim.SingularVertex != vertex)
                    continue;
                var curve = trim.ParameterCurve;
                var domain = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
                if (!(domain.Length > 0) || target.OffsetFrom(curve.Evaluate(domain.Min)).Length <= resolution ||
                    target.OffsetFrom(curve.Evaluate(domain.Max, SplineKnotSide.Left)).Length <= resolution)
                    continue;
                var drop = curve.DropPoint(target, new(InitialParameter: domain.Midpoint), domain).Solution;
                if (drop is not { } hit || hit.Distance > resolution ||
                    !(domain.Min < hit.Parameters.Min && hit.Parameters.Min < domain.Max))
                    continue;

                // A pole can have one spatial vertex and a whole interval of distinct UV sectors.
                var fraction = (hit.Parameters.Min - domain.Min) / domain.Length;
                var before = trim with { ParameterCurve = new NormalizedCurveSpan(curve, 0, fraction) };
                var after = trim with { ParameterCurve = new NormalizedCurveSpan(curve, fraction, 1) };
                var trims = new List<BrepTrim>(loop.TrimCount + 1);
                for (var index = 0; index < i; index++)
                    trims.Add(loop.GetTrim(index));
                trims.Add(trim.IsReversed ? after : before);
                trims.Add(trim.IsReversed ? before : after);
                for (var index = i + 1; index < loop.TrimCount; index++)
                    trims.Add(loop.GetTrim(index));
                var loops = (BrepLoop[])_loops.Clone();
                loops[loopId.Index] = new(trims.ToArray(), loop.Vertex);
                var radial = _authoredRadialUses is null ? null :
                    Array.ConvertAll(_authoredRadialUses, cycle => cycle is null ? null : Array.ConvertAll(cycle, Shift));
                return new(_vertices, _edges, loops, _faces, _shells, _regions, radial, tolerance: Tolerance);

                BrepEdgeUseReference Shift(BrepEdgeUseReference use) =>
                    use.TrimIndex > i && GetFace(use.Face).Loops[use.LoopIndex] == loopId
                        ? use with { TrimIndex = use.TrimIndex + 1 } : use;
            }
        }
        return this;
    }
}
