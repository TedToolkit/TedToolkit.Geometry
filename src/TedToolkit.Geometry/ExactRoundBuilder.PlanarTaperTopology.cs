using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private sealed record PlanarTaperFace(BrepFaceId Id, BrepLoopId Loop, AffineSurfaceChart Chart,
        Vector3d Inward, BrepEdgeUse[] Uses, Point3d[] Corners)
    {
        public Point3d ParameterPoint(Point3d point)
        {
            var uv = Chart.ParametersOf(point);
            return new(Chart.U.Clamp(uv.X), Chart.V.Clamp(uv.Y), 0);
        }
    }

    private sealed record PlanarTaperCap(PlanarTaperFace Face, BrepEdgeId FirstEdge, BrepEdgeId SecondEdge,
        Point3d FirstEnd, Point3d SecondEnd);

    private static bool TryReadPlanarRoundCap(Brep body, PlanarTaperFace[] faces, PlanarTaperFace first, PlanarTaperFace second,
        BrepEdgeId selected, BrepVertexId vertex, [NotNullWhen(true)] out PlanarTaperCap? cap)
    {
        cap = null;
        if (!FindEnd(first, out var firstEdge, out var firstEnd) || !FindEnd(second, out var secondEdge, out var secondEnd) ||
            body.Edges.ToArray().Count(edge => edge.StartVertex == vertex || edge.EndVertex == vertex) != 3)
            return false;
        var candidates = faces.Where(face => face.Uses.Any(use => use.Edge == firstEdge) &&
            face.Uses.Any(use => use.Edge == secondEdge)).ToArray();
        if (candidates.Length != 1 || candidates[0].Id == first.Id || candidates[0].Id == second.Id)
            return false;
        cap = new(candidates[0], firstEdge, secondEdge, firstEnd, secondEnd);
        return true;

        bool FindEnd(PlanarTaperFace face, out BrepEdgeId id, out Point3d point)
        {
            foreach (var use in face.Uses)
            {
                if (use.Edge == selected)
                    continue;
                var edge = body.GetEdge(use.Edge);
                var other = edge.StartVertex == vertex ? edge.EndVertex : edge.EndVertex == vertex ? edge.StartVertex : null;
                if (other is not { } end)
                    continue;
                id = use.Edge;
                point = body.GetVertex(end).Point;
                return true;
            }
            id = default;
            point = default;
            return false;
        }
    }

    private static bool TryReadTaperFaces(Brep body, double tolerance, out PlanarTaperFace[] faces)
    {
        faces = [];
        if (body.GetMaterialCensus() != (1, 0) || body.Shells.Length != 2 || !body.IsManifoldSolid)
            return false;
        var (exterior, material) = (body.Shells[0], body.Shells[1]);
        if (!body.GetRegion(exterior.Region).IsExterior)
            (exterior, material) = (material, exterior);
        if (!body.GetRegion(exterior.Region).IsExterior || body.GetRegion(material.Region).IsVoid ||
            material.Faces.Length != body.Faces.Length || exterior.Faces.Length != body.Faces.Length ||
            !material.WireEdges.IsEmpty || !exterior.WireEdges.IsEmpty)
            return false;
        foreach (var edge in body.Edges)
            if (edge.StartVertex is not { } a || edge.EndVertex is not { } b ||
                !FollowsBoxSegment(edge, body.GetVertex(a).Point, body.GetVertex(b).Point, tolerance))
                return false;
        faces = new PlanarTaperFace[body.Faces.Length];
        foreach (var side in material.Faces)
        {
            if (faces[side.Face.Index] is not null || !TryReadPlanarRoundFace(body, side, tolerance, out var face))
                return false;
            faces[side.Face.Index] = face;
        }
        return true;
    }

    private static bool TryReadPlanarRoundFace(Brep body, BrepFaceUse side, double tolerance,
        [NotNullWhen(true)] out PlanarTaperFace? planar, bool allowTwoTrimFace = false)
    {
        planar = null;
        var face = body.GetFace(side.Face);
        if (face.Loops.Length != 1 || !AffineSurfaceChart.TryCreate(face.Surface, out var chart))
            return false;
        var id = face.Loops[0];
        var loop = body.GetLoop(id);
        if (loop.Edges.Length < (allowTwoTrimFace ? 2 : 3) || loop.Edges.Length != loop.TrimCount)
            return false;
        var uses = loop.Edges.ToArray();
        var corners = new Point3d[uses.Length];
        BrepVertexId? first = null;
        BrepVertexId? next = null;
        for (var i = 0; i < uses.Length; i++)
        {
            var use = uses[i];
            var edge = body.GetEdge(use.Edge);
            var start = use.IsReversed ? edge.EndVertex : edge.StartVertex;
            if (start is not { } vertex || (i > 0 && start != next))
                return false;
            first ??= start;
            next = use.IsReversed ? edge.StartVertex : edge.EndVertex;
            corners[i] = body.GetVertex(vertex).Point;
            if (Math.Abs(chart.Frame.ToLocal(corners[i]).Z) > tolerance)
                return false;
        }
        if (next != first)
            return false;
        var inward = chart.Frame.ZAxis.Scale(side.IsReversed ? -1 : 1);
        planar = new(side.Face, id, chart, inward, uses, corners);
        return true;
    }

    private static bool ContainsRail(PlanarTaperFace face, BSplineCurve rail, double tolerance)
    {
        var normal = face.Chart.Frame.ZAxis;
        foreach (var control in rail.ControlPoints)
            if (Math.Abs(control.OffsetFrom(face.Chart.Frame.Origin).Dot(normal)) > tolerance)
                return false;
        for (var i = 0; i < face.Corners.Length; i++)
        {
            var point = face.Corners[i];
            var chord = face.Corners[(i + 1) % face.Corners.Length].OffsetFrom(point);
            if (!chord.TryNormalizeDirection(out var tangent))
                return false;
            var inward = normal.Cross(tangent);
            foreach (var corner in face.Corners)
                if (corner.OffsetFrom(point).Dot(inward) < -tolerance)
                    return false;
            foreach (var control in rail.ControlPoints)
                if (control.OffsetFrom(point).Dot(inward) < -tolerance)
                    return false;
        }
        return true;
    }

    private static bool FitsPlanarEndCut(Brep body, PlanarTaperFace cap, Point3d wide, Point3d first, Point3d last,
        BSplineCurve end, double tolerance, BrepFacePointLocation corner = BrepFacePointLocation.Interior, bool rectangular = false)
    {
        // Bound the cut by the corner and its two contact directions.
        var legA = first.OffsetFrom(wide);
        var legB = last.OffsetFrom(wide);
        var triangle = new PlanarSurface3d(wide, legA, legB);
        var epsilon = tolerance / Math.Min(legA.Length, legB.Length);
        foreach (var point in end.ControlPoints)
        {
            var uv = Coordinates(point);
            var extent = rectangular ? Math.Max(uv.X, uv.Y) : uv.X + uv.Y;
            if (!(uv.X >= -epsilon && uv.Y >= -epsilon && extent <= 1 + epsilon) ||
                Math.Abs(point.OffsetFrom(wide).Dot(cap.Inward)) > tolerance)
                return false;
        }
        var center = cap.Chart.ParametersOf(triangle.Evaluate(1d / 3, 1d / 3));
        if (body.ClassifyFaceUv(cap.Id, center, tolerance).Location != corner)
            return false;
        for (var i = 0; i < cap.Corners.Length; i++)
        {
            var a = Coordinates(cap.Corners[i]);
            var b = Coordinates(cap.Corners[(i + 1) % cap.Corners.Length]);
            var lo = 0d;
            var hi = 1d;
            if (Clip(a.X, b.X, ref lo, ref hi) && Clip(a.Y, b.Y, ref lo, ref hi) &&
                (rectangular ? Clip(1 - a.X, 1 - b.X, ref lo, ref hi) && Clip(1 - a.Y, 1 - b.Y, ref lo, ref hi) :
                    Clip(1 - a.X - a.Y, 1 - b.X - b.Y, ref lo, ref hi)))
                return false;
        }
        return true;

        Point2d Coordinates(Point3d point) => SurfaceProjector.ProjectPlaneDisplacement(triangle, point.OffsetFrom(wide)) ??
            throw new ArithmeticException("The cap triangle is too small for its parameter chart.");

        bool Clip(double start, double finish, ref double lo, ref double hi)
        {
            var rate = finish - start;
            if (rate == 0)
                return start > epsilon;
            var at = (epsilon - start) / rate;
            if (rate > 0)
                lo = Math.Max(lo, at);
            else
                hi = Math.Min(hi, at);
            return hi > lo;
        }
    }

    private static Brep AssemblePlanarTaper(Brep body, PlanarTaperFace[] charts, PlanarTaperFace first,
        PlanarTaperFace second, PlanarTaperCap? cap, BrepEdgeId selected,
        BrepVertexId wide, BrepVertexId tip, bool reversed, BSplineSurface surface, SplineRoundEnd end,
        BSplineCurve firstRail, BSplineCurve secondRail)
    {
        var capCount = cap is null ? 0 : 1;
        var vertices = new BrepVertex[body.Vertices.Length + capCount];
        body.Vertices.CopyTo(vertices);
        var last = cap is null ? wide : new BrepVertexId(vertices.Length - 1);
        var edges = new BrepEdge[body.Edges.Length + 1 + capCount];
        body.Edges.CopyTo(edges);
        var lastRail = new BrepEdgeId(body.Edges.Length);
        var capEdge = new BrepEdgeId(body.Edges.Length + 1);
        edges[selected.Index] = Edge(firstRail, wide, tip);
        edges[lastRail.Index] = Edge(secondRail, last, tip);
        if (cap is not null)
        {
            vertices[wide.Index] = new(firstRail.ControlPoints[0]);
            vertices[last.Index] = new(secondRail.ControlPoints[0]);
            edges[capEdge.Index] = Edge(end.Edge, wide, last);
            Shorten(cap.FirstEdge, wide);
            Shorten(cap.SecondEdge, last);
        }

        var loops = new BrepLoop[body.Loops.Length + 1];
        body.Loops.CopyTo(loops);
        var roundLoop = new BrepLoopId(body.Loops.Length);
        foreach (var face in charts)
        {
            if (face.Id != first.Id && face.Id != second.Id && face.Id != cap?.Face.Id)
                continue;
            var trims = new List<BrepEdgeUse>(face.Uses.Length + 1);
            foreach (var use in face.Uses)
            {
                if (use.Edge == selected)
                {
                    var id = face.Id == first.Id ? selected : lastRail;
                    trims.Add(new(id, use.IsReversed ^ reversed, Project(id, face)));
                }
                else if (cap is not null && (use.Edge == cap.FirstEdge || use.Edge == cap.SecondEdge))
                {
                    trims.Add(use with { ParameterCurve = Project(use.Edge, face) });
                    var originalEdge = body.GetEdge(use.Edge);
                    var previousEnd = use.IsReversed ? originalEdge.StartVertex : originalEdge.EndVertex;
                    if (face.Id == cap.Face.Id && previousEnd == wide)
                        trims.Add(new(capEdge, use.Edge == cap.SecondEdge, Project(capEdge, face)));
                }
                else
                    trims.Add(use);
            }
            loops[face.Loop.Index] = new(trims.ToArray());
        }

        var station = surface.DomainU.End;
        var section = new LineSegment3d(new(1, station, 0), new(0, station, 0));
        loops[roundLoop.Index] = new(new BrepTrim[]
        {
            cap is null ? new(null, wide, false, new LineSegment3d(default, new(1, 0, 0))) : new(capEdge, null, false, end.Trim),
            new(lastRail, null, false, RailTrim(1)),
            new(null, tip, false, section),
            new(selected, null, true, RailTrim(0)),
        });
        var faces = new BrepFace[body.Faces.Length + 1];
        body.Faces.CopyTo(faces);
        var round = new BrepFaceId(body.Faces.Length);
        faces[round.Index] = new(surface.SwapUV(), [roundLoop]);
        var shells = Array.ConvertAll(body.Shells.ToArray(), shell => new BrepShell(shell.Region,
            [.. shell.Faces, new(round, !body.GetRegion(shell.Region).IsVoid)]));
        return new(vertices, edges, loops, faces, shells, body.Regions.ToArray(), tolerance: body.Tolerance);

        static BrepEdge Edge(BSplineCurve curve, BrepVertexId start, BrepVertexId finish) =>
            new(curve, new(curve.DomainStart, curve.DomainEnd), start, finish);

        void Shorten(BrepEdgeId id, BrepVertexId replacement)
        {
            var edge = edges[id.Index];
            var start = edge.StartVertex == wide ? replacement : edge.StartVertex!.Value;
            var finish = edge.EndVertex == wide ? replacement : edge.EndVertex!.Value;
            edges[id.Index] = edge with { StartVertex = start, EndVertex = finish, Interval = new(0, 1),
                Curve = new LineSegment3d(vertices[start.Index].Point, vertices[finish.Index].Point), CurveLabel = null };
        }

        ICurve3d Project(BrepEdgeId id, PlanarTaperFace face)
        {
            var edge = edges[id.Index];
            if (edge.Curve is BSplineCurve spline)
                return new BSplineCurve(spline.Degree, Array.ConvertAll(spline.ControlPoints.ToArray(), face.ParameterPoint), spline.Knots, spline.Weights);
            return new LineSegment3d(face.ParameterPoint(vertices[edge.StartVertex!.Value.Index].Point),
                face.ParameterPoint(vertices[edge.EndVertex!.Value.Index].Point));
        }

        BSplineCurve RailTrim(double across) => new LineSegment3d(new(across, 0, 0), new(across, station, 0))
            .ToBSplineCurve().Reparameterize(new(0, station));
    }
}
