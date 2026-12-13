// Adapts whole_sphere in solidcore-step/src/assembly.rs and pole_seam in assembly/seams.rs. See NOTICE.

using System.Collections.Immutable;
using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Convert.Step;

public sealed partial class StepGeometryReader
{
    private static StepAnalyticCapSeam? PrepareAnalyticCap(ulong id, IBrepFaceLabel label, StepFaceBounds bounds,
        Frame3d frame, StepFaceTopology topology, double tolerance, IReadOnlySet<int>? polarLoops)
    {
        var chart = new BandCoordinates(frame);
        StepBandTrace? winding = null;
        var rim = -1;
        for (var i = 0; i < bounds.Edges.Count; i++)
        {
            if (polarLoops?.Contains(i) == true || TraceBandLoop(bounds.Edges[i], chart, topology, tolerance) is not { } trace)
                continue;
            if (winding is not null)
                return null;
            (rim, winding) = (i, trace);
        }
        if (winding is null || InferWindingPole(label, winding, frame, tolerance) is not { } pole)
            return null;
        var declared = bounds.Vertices.FindIndex(vertex => vertex.Point.OffsetFrom(pole.Point).Length <= tolerance);
        var clearance = ReadSeamClearance(bounds, frame, topology, tolerance, rim, rim, declared);
        foreach (var vertex in winding.Vertices.Take(100))
            if (clearance.IsClear(vertex.Angle) &&
                TryFindBandHit(winding, vertex.Angle, chart, topology, tolerance, out _))
                return new(rim, vertex.Hit, pole, declared);
        if (clearance.WidestClear() is { } angle &&
            TryFindBandHit(winding, angle, chart, topology, tolerance, out var hit))
            return new(rim, hit, pole, declared);
        throw new StepGeometryException(id, "The winding rim has no clear seam to the pole.");
    }

    private FaceRecord AppendAnalyticCap(PreparedStepFace face, StepFaceBounds bounds, StepAnalyticCapSeam cap,
        StepFaceTopology topology, List<LoopRecord> loops)
    {
        var first = topology.SeamVertex(cap.Rim);
        var rim = RotateToVertex(face.Id, bounds.Edges[cap.RimLoop], first, topology);
        StepVertex? declared = cap.PointBound >= 0 ? bounds.Vertices[cap.PointBound] : null;
        var otherEdges = bounds.Edges.Where((_, i) => i != cap.RimLoop).ToArray();
        var otherVertices = bounds.Vertices.Where((_, i) => i != cap.PointBound).ToList();
        if (face.Surface is PlacedRevolutionSurface3d revolution)
            return AppendRevolvedPoleCap(face, revolution, rim, first, declared, cap.Pole, otherEdges, otherVertices, topology, loops);
        return AppendPoleCap(face.Id, AnalyticLabel(face.Id, face.Surface), rim, declared, cap.Pole, face.Reversed,
            GetFaceTolerance(face.Id), topology, loops, otherEdges, otherVertices);
    }

    private FaceRecord AppendRevolvedPoleCap(PreparedStepFace face, PlacedRevolutionSurface3d revolution, FaceBoundaryUse[] rim,
        int start, StepVertex? vertex, StepPole pole, FaceBoundaryUse[][] otherEdges, List<StepVertex> otherVertices,
        StepFaceTopology topology, List<LoopRecord> loops)
    {
        var tolerance = GetFaceTolerance(face.Id);
        var point = Read(topology.Vertex(start).Point);
        var projector = new SurfaceProjector(revolution);
        if (!projector.TryProject(point, out var at, tolerance))
            throw new StepGeometryException(face.Id, "The revolution cap starts off its meridian.");
        var across = new ParameterInterval(pole.Parameter, at.Parameters.Y);
        var label = new RevolutionFaceLabel(revolution);
        var u = at.Parameters.X;
        var form = CreateAnalyticForm(face.Id, label, new(u, across.Min, u + Math.Tau, across.Max), tolerance);
        var uses = rim.Select(use => new ParameterLoopUse(use.Edge, use.IsReversed)).ToArray();
        if (!BrepConverter.TryRecoverFittedParameterLoop(form.Spline, topology.Edges, uses, out var ring, tolerance, form.ModeledDomain))
            throw new StepGeometryException(face.Id, "The revolution cap rim cannot be lifted onto the meridian chart.");
        var loop = ClosePoleLoop(face.Id, form.Spline, SurfaceParameterAxis.U, form.ModeledDomain.U, ring,
            start, at.Parameters.Y, vertex, pole, tolerance, topology, loops);
        return AppendAnalyticFaceBounds(face.Id, form, loop, ToParameterUses(otherEdges), otherVertices, face.Reversed, topology, loops, tolerance);
    }

    private static void AppendVertexLoops(ISurface3d surface, List<StepVertex> vertices, double tolerance, StepFaceTopology topology,
        List<LoopRecord> loops, ImmutableArray<int>.Builder indices)
    {
        if (vertices.Count == 0)
            return;
        var projector = new SurfaceProjector(surface);
        // solidcore-step/src/assembly.rs::finish measures a retained vertex loop on the analytic cone.
        var useConeReach = surface is ConeSurface3d;
        var limit = useConeReach ? double.PositiveInfinity : tolerance;
        foreach (var vertex in vertices)
        {
            if (!projector.TryProject(vertex.Point, out var projected, limit))
                throw new StepGeometryException(vertex.Id, "The vertex loop lies off the face support.");
            var index = topology.IndexVertex(vertex);
            if (useConeReach)
            {
                if (!topology.TryCoverVertexLoopGap(index, projected.Distance))
                    throw new StepGeometryException(vertex.Id, "The vertex loop lies off the face support beyond the allowed reach.");
            }
            else
                topology.SetVertexReach(index, projected.Point, tolerance);
            indices.Add(loops.Count);
            loops.Add(LoopRecord.FromVertex(index));
        }
    }

    private static FaceRecord AppendWholeSphere(ulong id, SphereFaceLabel sphere, List<StepVertex> vertices, bool reversed,
        double tolerance, StepFaceTopology topology, List<LoopRecord> loops)
    {
        var south = sphere.Frame.Origin.Along(sphere.Frame.ZAxis, -sphere.Radius);
        var north = sphere.Frame.Origin.Along(sphere.Frame.ZAxis, sphere.Radius);
        StepVertex? southVertex = null, northVertex = null;
        foreach (var vertex in vertices)
        {
            if (!TryReadPole(sphere, vertex, tolerance, out var pole))
                throw new StepGeometryException(id, $"Sphere vertex #{vertex.Id} is outside both pole tolerances.");
            if (pole.Parameter < 0)
                southVertex = vertex;
            else
                northVertex = vertex;
        }
        var lower = topology.IndexPoleVertex(southVertex, south, tolerance);
        var upper = topology.IndexPoleVertex(northVertex, north, tolerance);
        var form = CreateAnalyticForm(id, sphere, new(0, -Math.PI / 2, Math.Tau, Math.PI / 2), tolerance);
        var domain = form.ModeledDomain;
        var edge = form.CreateIsoTrimAtU(domain.Min.X).Curve;
        var seam = topology.AddSeam(edge, lower, upper);
        var index = loops.Count;
        loops.Add(new([
            PoleTrim(lower, new(domain.Min.X, domain.Min.Y), new(domain.Max.X, domain.Min.Y)),
            MeridianTrim(seam, edge, domain.Max.X, reversed: false),
            PoleTrim(upper, new(domain.Max.X, domain.Max.Y), new(domain.Min.X, domain.Max.Y)),
            MeridianTrim(seam, edge, domain.Min.X, reversed: true),
        ]));
        return BrepConverter.CreateAnalyticFace(form, [index], reversed);
    }

    private static FaceRecord AppendPoleCap(ulong id, IBrepFaceLabel label, FaceBoundaryUse[] rim, StepVertex? vertex, StepPole pole,
        bool reversed, double tolerance, StepFaceTopology topology, List<LoopRecord> loops,
        FaceBoundaryUse[][]? otherEdges = null, List<StepVertex>? otherVertices = null)
    {
        var first = topology.Edges[rim[0].Edge];
        var start = (rim[0].IsReversed ? first.EndVertex : first.StartVertex)!.Value;
        var point = Read(topology.Vertex(start).Point);
        var frame = label is ConeFaceLabel cone ? cone.Frame : ((SphereFaceLabel)label).Frame;
        var local = frame.ToLocal(point);
        var radial = frame.XAxis.Scale(local.X).Add(frame.YAxis.Scale(local.Y));
        if (!radial.TryNormalizeDirection(out var x) || !Frame3d.TryCreate(frame.Origin, x, frame.ZAxis.Cross(x), out var rotated) ||
            !LineSegment3d.TryCreate(point, pole.Point, out var probe))
            throw new StepGeometryException(id, "The cap boundary starts at an indeterminate meridian.");
        label = label is ConeFaceLabel c ? c with { Frame = rotated } : ((SphereFaceLabel)label) with { Frame = rotated };

        var spatial = rim.Select(use => topology.Modeled[use.Edge] with { IsReversed = use.IsReversed }).ToList();
        spatial.Add(new(probe, new(0, 1)));
        spatial.Add(new(probe, new(0, 1), true));
        if (!SurfaceBoundaryExtent.TryMeasure(label, [spatial], tolerance, out var domain) ||
            domain.Width < SurfaceSplineForm.WholeTurn)
            throw new StepGeometryException(id, "The boundary must wind once around its pole.");
        var rimParameter = label is ConeFaceLabel ? local.Z : Math.Atan2(local.Z, double.Hypot(local.X, local.Y));
        var low = rimParameter > pole.Parameter ? pole.Parameter : Math.Min(domain.Min.Y, rimParameter);
        var high = rimParameter > pole.Parameter ? Math.Max(domain.Max.Y, rimParameter) : pole.Parameter;
        var form = CreateAnalyticForm(id, label, new(0, low, Math.Tau, high), tolerance);
        var uses = rim.Select(use => new ParameterLoopUse(use.Edge, use.IsReversed)).ToArray();
        if (!BrepConverter.TryRecoverFittedParameterLoop(form.Spline, topology.Edges, uses, out var ring, tolerance, form.ModeledDomain))
            throw new StepGeometryException(id, "The cap rim cannot be lifted onto the meridian chart.");

        var rimV = form.ToSplineParameters(new(0, rimParameter)).Y;
        var poleV = form.ToSplineParameters(new(0, pole.Parameter)).Y;
        var loop = ClosePoleLoop(id, form.Spline, SurfaceParameterAxis.U, form.ModeledDomain.U, ring, start, rimV,
            vertex, pole with { Parameter = poleV }, tolerance, topology, loops);
        return AppendAnalyticFaceBounds(id, form, loop, ToParameterUses(otherEdges ?? []), otherVertices ?? [], reversed, topology, loops, tolerance);
    }

    private static int ClosePoleLoop(ulong id, BSplineSurface spline, SurfaceParameterAxis axis, ParameterInterval wrap,
        LoopRecord rim, int start, double rimAcross, StepVertex? vertex, StepPole pole, double tolerance,
        StepFaceTopology topology, List<LoopRecord> loops)
    {
        var windU = axis == SurfaceParameterAxis.U;
        var towardMin = pole.Parameter < rimAcross;
        var forward = towardMin != windU;
        var first = forward ? wrap.Min : wrap.Max;
        var last = forward ? wrap.Max : wrap.Min;
        if (rimAcross == pole.Parameter || !MatchesBandEnds(rim, first, last, rimAcross, axis))
            throw new StepGeometryException(id, "The rim does not meet both sides of the cap seam in boundary order.");

        var across = new ParameterInterval(rimAcross, pole.Parameter);
        var edge = windU ? spline.CreateIsoCurveAtU(wrap.Min, across) : spline.CreateIsoCurveAtV(wrap.Min, across);
        var apex = topology.IndexPoleVertex(vertex, pole.Point, tolerance);
        topology.SetVertexReach(start, edge.Evaluate(rimAcross), tolerance);
        var seam = topology.AddSeam(edge, towardMin ? apex : start, towardMin ? start : apex);
        var loop = loops.Count;
        loops.Add(new([.. rim.Trims,
            SeamTrim(seam, edge, axis, last, reversed: towardMin),
            PoleTrim(apex, BandPoint(axis, last, pole.Parameter), BandPoint(axis, first, pole.Parameter)),
            SeamTrim(seam, edge, axis, first, reversed: !towardMin)]));
        return loop;
    }

    private static bool TryReadPole(IBrepFaceLabel label, StepVertex vertex, double tolerance, out StepPole pole)
    {
        pole = default;
        switch (label)
        {
            case ConeFaceLabel { HalfAngleRadians: not 0 } cone:
                var height = -cone.RadiusAtOrigin / Math.Tan(cone.HalfAngleRadians);
                pole = new(cone.Frame.Origin.Along(cone.Frame.ZAxis, height), height);
                return pole.Point.IsFinite && vertex.Point.OffsetFrom(pole.Point).Length <= tolerance;
            case SphereFaceLabel sphere:
                var sign = sphere.Frame.ToLocal(vertex.Point).Z >= 0 ? 1 : -1;
                pole = new(sphere.Frame.Origin.Along(sphere.Frame.ZAxis, sign * sphere.Radius), sign * Math.PI / 2);
                return pole.Point.IsFinite && vertex.Point.OffsetFrom(pole.Point).Length <= tolerance;
            default:
                return false;
        }
    }

    private static Point2d TrimEnd(TrimRecord trim, bool start)
    {
        var curve = UvCurveConverter.ReadCurve((UvCurveRecord)trim.ParameterCurve);
        return start ^ trim.IsReversed ? curve.Evaluate(curve.DomainStart) :
            curve.Evaluate(curve.DomainEnd, SplineKnotSide.Left);
    }

    private static TrimRecord MeridianTrim(int edge, BSplineCurve curve, double u, bool reversed) =>
        SeamTrim(edge, curve, SurfaceParameterAxis.U, u, reversed);

    private static TrimRecord SeamTrim(int edge, BSplineCurve curve, SurfaceParameterAxis axis, double along, bool reversed) =>
        new(edge, null, reversed, TrimLine(BandPoint(axis, along, curve.DomainStart), BandPoint(axis, along, curve.DomainEnd),
            curve.DomainStart, curve.DomainEnd));

    private static Coordinate2 BandPoint(SurfaceParameterAxis axis, double along, double across) =>
        axis == SurfaceParameterAxis.U ? new(along, across) : new(across, along);

    private static TrimRecord PoleTrim(int vertex, Coordinate2 first, Coordinate2 last) =>
        new(null, vertex, false, TrimLine(first, last, 0, 1));

    private static SplineCurve2dRecord TrimLine(Coordinate2 first, Coordinate2 last, double start, double end) =>
        new(1, [first, last], [start, start, end, end]);

    private readonly record struct StepPole(Point3d Point, double Parameter);
    private sealed record StepAnalyticCapSeam(int RimLoop, StepBandHit Rim, StepPole Pole, int PointBound)
        : StepFaceSeam(SurfaceParameterAxis.U);
}
