// Adapts the local stitch in SolidCore's blend/fillet_executive/session/insertion. See NOTICE.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private sealed record OpenRoundEnd(BrepFaceId Face, BrepLoopId Loop, BrepEdgeId FirstEdge, BrepEdgeId SecondEdge,
        BSplineCurve Cut, ICurve3d RoundTrim, ICurve3d CapTrim, OpenRoundShortening First, OpenRoundShortening Second,
        BrepFace? ExtendedCap = null);

    private sealed record OpenRoundRail(BrepFaceId Face, BrepLoopId Loop, Func<BrepEdgeId, ICurve3d, ICurve3d> Trim);

    private readonly record struct OpenRoundShortening(ICurve3d Edge, ICurve3d CapTrim);

    private static bool TryAssembleOpenRound(Brep body, BrepEdgeId selected, BrepVertexId start, BrepVertexId end,
        PlanarTaperFace first, PlanarTaperFace second, PlanarTaperCap capStart, PlanarTaperCap capEnd,
        BSplineSurface surface, IBrepFaceLabel? label, [NotNullWhen(true)] out Brep? rounded)
    {
        var u = surface.ActiveSurfaceBounds.U;
        var v = surface.ActiveSurfaceBounds.V;
        var a = ReadPlanarCut(capStart, start, u.Min);
        var b = ReadPlanarCut(capEnd, end, u.Max);
        return TryAssembleOpenRound(body, selected, start, end, first, second, a, b, surface, label, out rounded);

        OpenRoundEnd ReadPlanarCut(PlanarTaperCap cap, BrepVertexId vertex, double station)
        {
            var cut = surface.CreateIsoCurveAtU(station);
            var trim = new LineSegment3d(new(station, v.Min, 0), new(station, v.Max, 0));
            return MakePlanarOpenRoundEnd(body, cap, vertex, cut, trim);
        }
    }

    private static OpenRoundEnd MakePlanarOpenRoundEnd(Brep body, PlanarTaperCap cap, BrepVertexId vertex,
        BSplineCurve cut, ICurve3d roundTrim) => new(cap.Face.Id, cap.Face.Loop, cap.FirstEdge, cap.SecondEdge,
        cut, roundTrim, ProjectOpenTrim(cut, cap.Face), ShortenPlanarOpenEdge(body, cap.Face, cap.FirstEdge, vertex,
            cap.FirstEnd, cut.ControlPoints[0]), ShortenPlanarOpenEdge(body, cap.Face, cap.SecondEdge, vertex, cap.SecondEnd,
            cut.ControlPoints[^1]));

    private static OpenRoundShortening ShortenPlanarOpenEdge(Brep body, PlanarTaperFace face, BrepEdgeId edge,
        BrepVertexId vertex, Point3d far, Point3d near)
    {
        var line = body.GetEdge(edge).StartVertex == vertex ? new LineSegment3d(near, far) : new LineSegment3d(far, near);
        return new(line, ProjectOpenTrim(line, face));
    }

    private static ICurve3d ProjectOpenTrim(ICurve3d curve, PlanarTaperFace face) => curve switch
    {
        BSplineCurve spline => new BSplineCurve(spline.Degree,
            Array.ConvertAll(spline.ControlPoints.ToArray(), face.ParameterPoint), spline.Knots, spline.Weights),
        LineSegment3d line => new LineSegment3d(face.ParameterPoint(line.Start), face.ParameterPoint(line.End)),
        _ => throw new ArithmeticException("An edited planar trim requires a line or a spline."),
    };

    private static bool TryAssembleOpenRound(Brep body, BrepEdgeId selected, BrepVertexId start, BrepVertexId end,
        PlanarTaperFace first, PlanarTaperFace second, OpenRoundEnd capStart, OpenRoundEnd capEnd,
        BSplineSurface surface, IBrepFaceLabel? label, [NotNullWhen(true)] out Brep? rounded) =>
        TryAssembleOpenRound(body, selected, start, end, PlanarRoundRail(first), PlanarRoundRail(second),
            capStart, capEnd, surface, label, out rounded);

    private static OpenRoundRail PlanarRoundRail(PlanarTaperFace face) =>
        new(face.Id, face.Loop, (_, curve) => ProjectOpenTrim(curve, face));

    private static bool TryAssembleOpenRound(Brep body, BrepEdgeId selected, BrepVertexId start, BrepVertexId end,
        OpenRoundRail first, OpenRoundRail second, OpenRoundEnd capStart, OpenRoundEnd capEnd,
        BSplineSurface surface, IBrepFaceLabel? label, [NotNullWhen(true)] out Brep? rounded)
    {
        rounded = null;
        var startB = new BrepVertexId(body.Vertices.Length);
        var endB = new BrepVertexId(body.Vertices.Length + 1);
        var railB = new BrepEdgeId(body.Edges.Length);
        var edgeStart = new BrepEdgeId(body.Edges.Length + 1);
        var edgeEnd = new BrepEdgeId(body.Edges.Length + 2);
        var round = new BrepFaceId(body.Faces.Length);
        var roundLoop = new BrepLoopId(body.Loops.Length);
        var v = surface.ActiveSurfaceBounds.V;
        var startCut = capStart.Cut;
        var lastCut = capEnd.Cut;
        var vertices = new BrepVertex[body.Vertices.Length + 2];
        body.Vertices.CopyTo(vertices);
        vertices[start.Index] = new(startCut.ControlPoints[0]);
        vertices[startB.Index] = new(startCut.ControlPoints[^1]);
        vertices[end.Index] = new(lastCut.ControlPoints[0]);
        vertices[endB.Index] = new(lastCut.ControlPoints[^1]);

        var edges = new BrepEdge[body.Edges.Length + 3];
        body.Edges.CopyTo(edges);
        var a0 = capStart.RoundTrim.Evaluate(capStart.RoundTrim.DomainStart);
        var a1 = capEnd.RoundTrim.Evaluate(capEnd.RoundTrim.DomainStart);
        var b0 = capStart.RoundTrim.Evaluate(capStart.RoundTrim.DomainEnd);
        var b1 = capEnd.RoundTrim.Evaluate(capEnd.RoundTrim.DomainEnd);
        edges[selected.Index] = Edge(surface.CreateIsoCurveAtV(v.Min, new(a0.X, a1.X)), start, end);
        edges[railB.Index] = Edge(surface.CreateIsoCurveAtV(v.Max, new(b0.X, b1.X)), startB, endB);
        edges[edgeStart.Index] = Edge(startCut, start, startB);
        edges[edgeEnd.Index] = Edge(lastCut, end, endB);
        Dictionary<BrepEdgeId, (BrepVertexId Source, BrepVertexId Target, OpenRoundShortening Cut)> shortened = new(4);
        if (!shortened.TryAdd(capStart.FirstEdge, (start, start, capStart.First)) ||
            !shortened.TryAdd(capStart.SecondEdge, (start, startB, capStart.Second)) ||
            !shortened.TryAdd(capEnd.FirstEdge, (end, end, capEnd.First)) ||
            !shortened.TryAdd(capEnd.SecondEdge, (end, endB, capEnd.Second)))
            return false;
        foreach (var (id, (at, replacement, cut)) in shortened)
        {
            var edge = edges[id.Index];
            var a = edge.StartVertex == at ? replacement : edge.StartVertex!.Value;
            var b = edge.EndVertex == at ? replacement : edge.EndVertex!.Value;
            edges[id.Index] = edge with { StartVertex = a, EndVertex = b,
                Interval = new(cut.Edge.DomainStart, cut.Edge.DomainEnd), CurveLabel = null, Curve = cut.Edge };
        }

        var loops = new BrepLoop[body.Loops.Length + 1];
        body.Loops.CopyTo(loops);
        Rewrite(first, selected);
        Rewrite(second, railB);
        RewriteCap(capStart, start, edgeStart);
        RewriteCap(capEnd, end, edgeEnd);
        loops[roundLoop.Index] = new(new BrepEdgeUse[]
        {
            new(selected, false, MatchInterval(selected, new LineSegment3d(a0, a1))),
            new(edgeEnd, false, MatchInterval(edgeEnd, capEnd.RoundTrim)),
            new(railB, true, MatchInterval(railB, new LineSegment3d(b0, b1))),
            new(edgeStart, true, MatchInterval(edgeStart, capStart.RoundTrim)),
        });

        var shells = body.Shells.ToArray();
        bool? material = null;
        for (var i = 0; i < shells.Length; i++)
        {
            var shell = shells[i];
            var reversed = !Direction(shell, first.Face, first.Loop, selected);
            // Every new edge must have opposite directed uses on the two incident faces.
            if (Direction(shell, second.Face, second.Loop, railB) != reversed ||
                Direction(shell, capStart.Face, capStart.Loop, edgeStart) != reversed ||
                Direction(shell, capEnd.Face, capEnd.Loop, edgeEnd) == reversed)
                return false;
            if (!body.GetRegion(shell.Region).IsVoid)
                material = reversed;
            shells[i] = new(shell.Region, [.. shell.Faces, new BrepFaceUse(round, reversed)]);
        }
        if (material is not { } orientation)
            return false;
        var faces = new BrepFace[body.Faces.Length + 1];
        body.Faces.CopyTo(faces);
        if (capStart.ExtendedCap is { } extendedStart)
            faces[capStart.Face.Index] = extendedStart;
        if (capEnd.ExtendedCap is { } extendedEnd)
            faces[capEnd.Face.Index] = extendedEnd;
        faces[round.Index] = new(surface, [roundLoop], orientation, surfaceLabel: label);
        var result = new Brep(vertices, edges, loops, faces, shells, body.Regions.ToArray(), tolerance: body.Tolerance);
        if (!result.IsManifoldSolid)
            return false;
        rounded = result;
        return true;

        void Rewrite(OpenRoundRail face, BrepEdgeId rail)
        {
            var uses = body.GetLoop(face.Loop).Edges;
            var trims = new List<BrepEdgeUse>(uses.Length);
            foreach (var use in uses)
            {
                if (use.Edge == selected)
                    trims.Add(new(rail, use.IsReversed, MatchInterval(rail, face.Trim(rail, edges[rail.Index].Curve))));
                else if (shortened.ContainsKey(use.Edge))
                    trims.Add(use with { ParameterCurve = MatchInterval(use.Edge, face.Trim(use.Edge, edges[use.Edge.Index].Curve)) });
                else
                    trims.Add(use);
            }
            loops[face.Loop.Index] = new(trims.ToArray());
        }

        void RewriteCap(OpenRoundEnd cap, BrepVertexId vertex, BrepEdgeId section)
        {
            var original = body.GetLoop(cap.Loop).Edges;
            var trims = new List<BrepEdgeUse>(original.Length + 1);
            foreach (var use in original)
            {
                if (use.Edge != cap.FirstEdge && use.Edge != cap.SecondEdge)
                {
                    trims.Add(use);
                    continue;
                }
                trims.Add(use with { ParameterCurve = MatchInterval(use.Edge, shortened[use.Edge].Cut.CapTrim) });
                var old = body.GetEdge(use.Edge);
                if ((use.IsReversed ? old.StartVertex : old.EndVertex) == vertex)
                    trims.Add(new(section, use.Edge == cap.SecondEdge, MatchInterval(section, cap.CapTrim)));
            }
            loops[cap.Loop.Index] = new(trims.ToArray());
        }

        bool Direction(BrepShell shell, BrepFaceId face, BrepLoopId loop, BrepEdgeId edge)
        {
            var side = shell.Faces.ToArray().Single(use => use.Face == face);
            var trim = loops[loop.Index].Edges.ToArray().Single(use => use.Edge == edge);
            return side.IsReversed ^ trim.IsReversed;
        }

        ICurve3d MatchInterval(BrepEdgeId id, ICurve3d trim)
        {
            var range = edges[id.Index].Interval;
            var authored = new ParameterInterval(trim.DomainStart, trim.DomainEnd);
            if (range == authored)
                return trim;
            return BrepCurveGeometry.ReadExactAffineSpline(trim, authored)?.Reparameterize(range)
                ?? throw new ArithmeticException("An edited trim must use the parameter interval of its edge.");
        }

        static BrepEdge Edge(BSplineCurve curve, BrepVertexId a, BrepVertexId b) =>
            new(curve, new(curve.DomainStart, curve.DomainEnd), a, b);
    }
}
