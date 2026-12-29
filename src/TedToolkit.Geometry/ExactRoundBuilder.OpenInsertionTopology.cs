// Adapts the local stitch in SolidCore's blend/fillet_executive/session/insertion. See NOTICE.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private sealed record OpenRoundEnd(BrepFaceId Face, BrepLoopId Loop, BrepEdgeId FirstEdge, BrepEdgeId SecondEdge,
        BSplineCurve Cut, ICurve3d RoundTrim, ICurve3d CapTrim, OpenRoundShortening First, OpenRoundShortening Second,
        BrepFace? ExtendedCap = null, bool UsesHeldEndClocks = false);

    private sealed record OpenRoundRail(BrepFaceId Face, BrepLoopId Loop, Func<BrepEdgeId, ICurve3d, ICurve3d> Trim);

    private readonly record struct OpenRoundShortening(ICurve3d Edge, ICurve3d CapTrim, ParameterInterval? HeldClock = null,
        bool PreserveRayTraversal = false);

    private static bool TryAssembleOpenRound(Brep body, BrepEdgeId selected, BrepVertexId start, BrepVertexId end,
        PlanarTaperFace first, PlanarTaperFace second, PlanarTaperCap capStart, PlanarTaperCap capEnd,
        BSplineSurface surface, IBrepFaceLabel? label, [NotNullWhen(true)] out Brep? rounded,
        bool preserveShortenedForms = false, bool clipAuthoredClocks = false)
    {
        var u = surface.ActiveSurfaceBounds.U;
        var v = surface.ActiveSurfaceBounds.V;
        var a = ReadPlanarCut(capStart, start, u.Min);
        var b = ReadPlanarCut(capEnd, end, u.Max);
        return TryAssembleOpenRound(body, selected, start, end, first, second, a, b, surface, label, out rounded,
            preserveShortenedForms, clipAuthoredClocks);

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
        BSplineSurface surface, IBrepFaceLabel? label, [NotNullWhen(true)] out Brep? rounded,
        bool preserveShortenedForms = false, bool clipAuthoredClocks = false, double contactReach = 0,
        bool preserveLocalEndClocks = false, bool combineOpposedHeldCuts = false) =>
        TryAssembleOpenRound(body, selected, start, end, PlanarRoundRail(first), PlanarRoundRail(second),
            capStart, capEnd, surface, label, out rounded, preserveShortenedForms, clipAuthoredClocks, contactReach,
            preserveLocalEndClocks, combineOpposedHeldCuts);

    private static OpenRoundRail PlanarRoundRail(PlanarTaperFace face) =>
        new(face.Id, face.Loop, (_, curve) => ProjectOpenTrim(curve, face));

    private static bool TryAssembleOpenRound(Brep body, BrepEdgeId selected, BrepVertexId start, BrepVertexId end,
        OpenRoundRail first, OpenRoundRail second, OpenRoundEnd capStart, OpenRoundEnd capEnd,
        BSplineSurface surface, IBrepFaceLabel? label, [NotNullWhen(true)] out Brep? rounded,
        bool preserveShortenedForms = false, bool clipAuthoredClocks = false, double contactReach = 0,
        bool preserveLocalEndClocks = false, bool combineOpposedHeldCuts = false)
    {
        rounded = null;
        if (capStart.Loop == capEnd.Loop && (capStart.ExtendedCap is not null || capEnd.ExtendedCap is not null))
            return false;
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
        if (preserveLocalEndClocks)
        {
            vertices[start.Index] = vertices[start.Index] with { Tolerance = body.GetVertex(start).Tolerance };
            vertices[end.Index] = vertices[end.Index] with { Tolerance = body.GetVertex(end).Tolerance };
        }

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
        Dictionary<BrepEdgeId, (BrepVertexId Source, BrepVertexId Target, OpenRoundShortening Cut)>? opposed = null;
        if (!StageCut(capStart.FirstEdge, start, start, capStart.First) ||
            !StageCut(capStart.SecondEdge, start, startB, capStart.Second) ||
            !StageCut(capEnd.FirstEdge, end, end, capEnd.First) ||
            !StageCut(capEnd.SecondEdge, end, endB, capEnd.Second))
            return false;
        foreach (var (id, (at, replacement, cut)) in shortened)
        {
            var edge = edges[id.Index];
            if (opposed is not null && opposed.TryGetValue(id, out var opposite))
            {
                if (edge.StartVertex != at && edge.EndVertex != at ||
                    opposite.Source != (edge.StartVertex == at ? edge.EndVertex : edge.StartVertex) ||
                    cut.HeldClock is null || opposite.Cut.HeldClock is null ||
                    !TryKeepLocalCylinderClock(edge, at, cut.Edge, contactReach, out var retained,
                        cut.HeldClock, cut.PreserveRayTraversal) ||
                    !TryKeepLocalCylinderClock(edge, opposite.Source, opposite.Cut.Edge, contactReach, out var retainedOpposite,
                        opposite.Cut.HeldClock, opposite.Cut.PreserveRayTraversal))
                    return false;

                // Both end cuts hold the same authored carrier at opposite ends.
                // Keep only their common interval and the two original corner replacements.
                var atStart = edge.StartVertex == at;
                var lo = atStart ? retained.Interval.Min : retainedOpposite.Interval.Min;
                var hi = atStart ? retainedOpposite.Interval.Max : retained.Interval.Max;
                if (!(lo < hi))
                    return false;
                edges[id.Index] = (retained with
                {
                    Interval = new(lo, hi),
                    StartVertex = atStart ? replacement : opposite.Target,
                    EndVertex = atStart ? opposite.Target : replacement,
                }).WithNativeCarrier(edge.IsNativeBareLine, edge.NativeLineBasis);
                continue;
            }
            var a = edge.StartVertex == at ? replacement : edge.StartVertex!.Value;
            var b = edge.EndVertex == at ? replacement : edge.EndVertex!.Value;
            if (preserveLocalEndClocks && (at == start ? capStart.UsesHeldEndClocks : capEnd.UsesHeldEndClocks))
            {
                if (!TryKeepLocalCylinderClock(edge, at, cut.Edge, contactReach, out var kept, cut.HeldClock, cut.PreserveRayTraversal))
                    return false;
                edges[id.Index] = kept with { StartVertex = a, EndVertex = b };
            }
            else if (contactReach > 0)
            {
                if (!TryKeepPairedEndClock(edge, at, cut.Edge, contactReach, out var kept))
                    return false;
                edges[id.Index] = kept with { StartVertex = a, EndVertex = b };
            }
            else if (clipAuthoredClocks)
            {
                if (!TryClipInnerLPrismEdge(edge, at, vertices[replacement.Index].Point, out var kept))
                    return false;
                edges[id.Index] = kept with { StartVertex = a, EndVertex = b };
            }
            else
            {
                var curve = MatchShortenedForm(cut.Edge, edge.Curve);
                edges[id.Index] = edge with { StartVertex = a, EndVertex = b,
                    Interval = new(curve.DomainStart, curve.DomainEnd), CurveLabel = null, Curve = curve };
            }
        }
        if (contactReach > 0 && (!ReadContactZone(start) || !ReadContactZone(startB) ||
                !ReadContactZone(end) || !ReadContactZone(endB)))
            return false;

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

        bool StageCut(BrepEdgeId id, BrepVertexId at, BrepVertexId target, OpenRoundShortening cut)
        {
            if (shortened.TryAdd(id, (at, target, cut)))
                return true;
            return combineOpposedHeldCuts && preserveLocalEndClocks && capStart.UsesHeldEndClocks && capEnd.UsesHeldEndClocks &&
                (opposed ??= new()).TryAdd(id, (at, target, cut));
        }

        bool ReadContactZone(BrepVertexId id)
        {
            var vertex = vertices[id.Index];
            var zone = vertex.Tolerance;
            foreach (var edge in edges)
            {
                var atStart = edge.StartVertex == id;
                if (!atStart && edge.EndVertex != id)
                    continue;
                var endpoint = atStart ? edge.Curve.Evaluate(edge.Interval.Min, SplineKnotSide.Right) :
                    edge.Curve.Evaluate(edge.Interval.Max, SplineKnotSide.Left);
                if (endpoint == vertex.Point)
                    continue;
                if (!CurveGapQueries.TryBoundPointDistance(endpoint, vertex.Point, out var gap))
                    return false;
                var measured = ((RoundedInterval)gap).TightMultiply(2).TightMultiply(1.1).High;
                if (!(measured <= contactReach))
                    return false;
                zone = Math.Max(zone, measured);
            }
            vertices[id.Index] = vertex with { Tolerance = zone };
            return true;
        }

        void Rewrite(OpenRoundRail face, BrepEdgeId rail)
        {
            var uses = body.GetLoop(face.Loop).Edges;
            var trims = new List<BrepEdgeUse>(uses.Length);
            foreach (var use in uses)
            {
                if (use.Edge == selected)
                    trims.Add(new(rail, use.IsReversed, MatchInterval(rail, face.Trim(rail, edges[rail.Index].Curve))));
                else if (shortened.ContainsKey(use.Edge))
                    trims.Add(use with { ParameterCurve = clipAuthoredClocks || contactReach > 0 ? ClipAuthoredTrim(use) : MatchInterval(use.Edge,
                        MatchShortenedForm(face.Trim(use.Edge, edges[use.Edge.Index].Curve), use.ParameterCurve)) });
                else
                    trims.Add(use);
            }
            loops[face.Loop.Index] = new(trims.ToArray());
        }

        void RewriteCap(OpenRoundEnd cap, BrepVertexId vertex, BrepEdgeId section)
        {
            // Two distinct section ribs can trim separate corners of one cylindrical loop.
            var original = loops[cap.Loop.Index].Edges;
            var trims = new List<BrepEdgeUse>(original.Length + 1);
            foreach (var use in original)
            {
                if (use.Edge != cap.FirstEdge && use.Edge != cap.SecondEdge)
                {
                    trims.Add(use);
                    continue;
                }
                trims.Add(use with { ParameterCurve = clipAuthoredClocks || contactReach > 0 ? ClipAuthoredTrim(use) : MatchInterval(use.Edge,
                    MatchShortenedForm(shortened[use.Edge].Cut.CapTrim, use.ParameterCurve)) });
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

        ICurve3d MatchShortenedForm(ICurve3d curve, ICurve3d original) =>
            preserveShortenedForms ? (curve, original) switch
            {
                (LineSegment3d line, BSplineCurve) => line.ToBSplineCurve(),
                (BSplineCurve spline, LineSegment3d) => new LineSegment3d(spline.ControlPoints[0], spline.ControlPoints[^1]),
                _ => curve,
            } : curve;

        ICurve3d ClipAuthoredTrim(BrepEdgeUse use)
        {
            var original = body.GetEdge(use.Edge).Interval;
            var held = edges[use.Edge.Index].Interval;
            if (preserveLocalEndClocks)
            {
                var basis = use.ParameterCurve;
                while (basis is BoundedUvCurve bounded)
                    basis = bounded.Source;
                return new BoundedUvCurve(basis, held);
            }
            if (contactReach > 0 && use.ParameterCurve is HomogeneousBSplineCurve2d rational)
            {
                var piece = rational.EmbeddedCurve.Extract(held);
                var controls = Array.ConvertAll(piece.ControlPoints.ToArray(), control => new HomogeneousPoint2d(
                    new(control.Numerator.X, control.Numerator.Y), control.Weight));
                return new HomogeneousBSplineCurve2d(piece.Degree, controls, piece.Knots);
            }
            var originalForm = contactReach > 0 ? BrepCurveGeometry.ReadExactAffineSpline(use.ParameterCurve, original) :
                ReadInnerLPrismAffineForm(use.ParameterCurve, original);
            var clipped = originalForm?.Extract(held) ?? throw new ArithmeticException("The retained trim has no authored curve to clip.");
            return use.ParameterCurve is BSplineCurve2d ? BSplineCurve2d.FromPolynomialFit(clipped) : clipped;
        }

        ICurve3d MatchInterval(BrepEdgeId id, ICurve3d trim)
        {
            var range = edges[id.Index].Interval;
            var authored = new ParameterInterval(trim.DomainStart, trim.DomainEnd);
            var matched = range == authored ? trim : BrepCurveGeometry.ReadExactAffineSpline(trim, authored)?.Reparameterize(range)
                ?? throw new ArithmeticException("An edited trim must use the parameter interval of its edge.");
            return contactReach > 0 && matched is BSplineCurve { Weights.IsEmpty: true } spline ?
                BSplineCurve2d.FromPolynomialFit(spline) : matched;
        }

        static BrepEdge Edge(BSplineCurve curve, BrepVertexId a, BrepVertexId b) =>
            new(curve, new(curve.DomainStart, curve.DomainEnd), a, b);
    }

    private static bool TryKeepPairedEndClock(BrepEdge original, BrepVertexId contact, ICurve3d shortened,
        double reach, out BrepEdge kept)
    {
        kept = default;
        var capClock = new ParameterInterval(shortened.DomainStart, shortened.DomainEnd);
        var authored = original.Interval;
        if (original is not { CurveLabel: null, IsNativeBareLine: null, MassAttribute: null } ||
            original.StartVertex != contact && original.EndVertex != contact ||
            !(capClock.Length > 0 && double.IsFinite(capClock.Length)) ||
            BrepCurveGeometry.ReadExactAffineSpline(original.Curve, authored) is not { } source)
            return false;

        var fromStart = original.StartVertex == contact;
        // The circumferential cap cut may already have the original edge's clock.
        if (capClock.IsContainedBy(authored) && capClock.Length < authored.Length &&
            (fromStart ? capClock.Max == authored.Max : capClock.Min == authored.Min) &&
            capClock.IsContainedBy(new(source.DomainStart, source.DomainEnd)) &&
            source.TryBoundCorrespondenceGap(capClock, shortened, capClock, out var sameClockGap) && sameClockGap <= reach)
        {
            kept = original with { Curve = source.Extract(capClock), Interval = capClock };
            return true;
        }

        // An axial cap isocurve can instead use model distance as its clock. Project its
        // contact onto the original affine edge and prove the whole retained correspondence
        // on the two increasing intervals separately. The original far endpoint stays held.
        if (source is not { Degree: 1, ControlPoints.Length: 2 } ||
            !(source.Weights.IsEmpty || source.Weights is [var weight, var equal] && weight == equal && weight > 0))
            return false;
        var point = fromStart ? shortened.Evaluate(capClock.Min, SplineKnotSide.Right) :
            shortened.Evaluate(capClock.Max, SplineKnotSide.Left);
        if (!TryClipInnerLPrismEdge(original with { Curve = source }, contact, point, out var clipped) ||
            !clipped.Curve.TryBoundCorrespondenceGap(clipped.Interval, shortened, capClock, out var gap) || !(gap <= reach))
            return false;
        kept = original with { Curve = clipped.Curve, Interval = clipped.Interval };
        return true;
    }
}
