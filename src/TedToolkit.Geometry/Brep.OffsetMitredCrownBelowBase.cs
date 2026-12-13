// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the crown extension and crease trimming in offset/offset_executive/p2.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private readonly record struct MitredCrownCutRow(bool AngularU, double Station)
    {
        internal Point2d Through(Point3d uv) => AngularU ? new(Station, uv.Y) : new(uv.X, Station);
    }

    private Brep? TryOffsetMitredCrownBelowBase(BrepFaceId selected, MitredCrownOffsetStock stock, double distance,
        double room, double budget, CancellationToken cancellationToken, SupportOffsetLineage? lineage)
    {
        try
        {
            var height = ((RoundedInterval)stock.Height).TightAdd(distance);
            var depthIntoRound = ((RoundedInterval)stock.Radius).TightSubtract(height);
            if (!(distance < 0 && budget > 0 && budget < room / 8 && height.Low > 16 * budget &&
                    depthIntoRound.Low > 16 * budget) ||
                ReadMitredCrownBaseBoundary(selected, stock) is not { } boundary)
                return null;

            var (baseFace, rails, corners) = boundary;
            var baseSupport = GetFace(baseFace);
            if (baseSupport.Plane is not { } plane)
                return null;
            var baseDomain = baseSupport.ModeledDomain ?? baseSupport.NurbsForm.ActiveSurfaceBounds;
            var cutLevel = stock.Height + distance;
            var intoRound = stock.Radius - cutLevel;
            var inset = intoRound * intoRound / (stock.Radius + Math.Sqrt(cutLevel * (stock.Radius + intoRound)));
            if (!(inset > budget && double.IsFinite(inset)))
                return null;

            var displacement = stock.Frame.ZAxis.Scale(-distance);
            var move = new Transform3d(displacement.AsPoint(), new(1, 0, 0), new(0, 1, 0), new(0, 0, 1));
            var faces = (BrepFace[])_faces.Clone();
            faces[selected.Index] = MapFace(faces[selected.Index], move, reverse: false);
            var rows = new Dictionary<BrepFaceId, MitredCrownCutRow>();
            foreach (var round in stock.Rounds)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var source = GetFace(round);
                var form = source.NurbsForm;
                var angularU = form.DegreeU == 2;
                var domain = form.ActiveSurfaceBounds;
                var profile = angularU ? form.CreateIsoCurveAtV(domain.V.Midpoint) : form.CreateIsoCurveAtU(domain.U.Midpoint);
                if (!TryFindMitredCrownPlaneCut(profile, angularU ? domain.U : domain.V, stock.Frame, cutLevel, budget,
                        out var station))
                    return null;
                rows.Add(round, new(angularU, station));
                var moved = MapFace(source, move, reverse: false);
                if (source.SurfaceLabel is not CylinderFaceLabel before || moved.SurfaceLabel is not CylinderFaceLabel after ||
                    before.Radius != after.Radius)
                    return null;
                faces[round.Index] = moved;
            }
            foreach (var point in faces[selected.Index].Surface.ControlPoints)
                if (ToMitredBottomLocal(stock.Frame, point).Z.TightAdd(distance).Magnitude > budget)
                    return null;

            var vertices = (BrepVertex[])_vertices.Clone();
            for (var i = 0; i < vertices.Length; i++)
                if (stock.VertexLayer[i] == 0)
                    vertices[i] = vertices[i] with { Point = MapPoint(move, vertices[i].Point) };
            var edges = (BrepEdge[])_edges.Clone();
            var loops = (BrepLoop[])_loops.Clone();
            var trims = new Dictionary<(BrepFaceId Face, BrepVertexId Corner), Point2d>();
            var floor = new Dictionary<BrepVertexId, Point2d>();
            var lowerRails = rails.Values.ToHashSet();
            for (var i = 0; i < edges.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var id = new BrepEdgeId(i);
                var edge = edges[i];
                var start = edge.StartVertex!.Value;
                var end = edge.EndVertex!.Value;
                var a = stock.VertexLayer[start.Index];
                var b = stock.VertexLayer[end.Index];
                if (a == 2 || b == 2 || lowerRails.Contains(id))
                {
                    if (edge.MassAttribute is not null)
                        return null;
                    continue;
                }

                var label = MapEdgeLabel(edge.CurveLabel, move);
                if (edge.CurveLabel is not null && label is null)
                    return null;
                var moved = (edge with { Curve = MapCurve(edge.Curve, move), CurveLabel = label })
                    .WithNativeCarrier(edge.IsNativeBareLine, MapNativeLineBasis(edge.NativeLineBasis, move));
                if (a == 0 && b == 0)
                    edges[i] = moved;
                else if (!TryClipMitredCrownCorner(id, edge, moved, a == 1, out edges[i]))
                    return null;
            }
            if (floor.Count != 4 || trims.Count != 8)
                return null;

            var baseGuides = new Dictionary<BrepEdgeId, BSplineCurve2d>();
            foreach (var railId in lowerRails)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (!TryBuildCrownFloorRail(railId, corners, rows, floor, trims, vertices, loops, faces, budget,
                        out edges[railId.Index], out var cap))
                    return null;
                baseGuides.Add(railId, cap);
            }
            return AssembleMitredCrownBase(stock, baseFace, rails, vertices, edges, loops, faces, room, budget,
                cancellationToken, lineage, baseGuides);

            bool TryClipMitredCrownCorner(BrepEdgeId id, BrepEdge source, BrepEdge moved, bool lowRemoved, out BrepEdge edge)
            {
                edge = default;
                var tangent = (lowRemoved ? source.StartVertex : source.EndVertex)!.Value;
                if (!corners.TryGetValue(tangent, out var corner) || GetVertex(tangent).MassAttribute is not null ||
                    GetVertex(corner).MassAttribute is not null ||
                    !TryFindMitredCrownPlaneCut(source.Curve, source.Interval, stock.Frame, cutLevel, budget, out var cut))
                    return false;

                var point = moved.Curve.Evaluate(cut);
                if (!plane.TryDropPoint(point, out var foot, baseDomain, maximumDistance: budget) ||
                    !CurveGapQueries.TryBoundPointDistance(point, foot.Point, out var displacementBound) || displacementBound > budget)
                    return false;
                var actual = ToMitredBottomLocal(stock.Frame, foot.Point);
                var original = ToMitredBottomLocal(stock.Frame, GetVertex(corner).Point);
                if (!FitsInset(original.X, actual.X) || !FitsInset(original.Y, actual.Y) ||
                    actual.Z.TightSubtract(stock.Height).Magnitude > budget || !floor.TryAdd(corner, foot.Parameters))
                    return false;
                vertices[corner.Index] = vertices[corner.Index] with { Point = foot.Point };

                var active = lowRemoved ? new ParameterInterval(cut, source.Interval.Max) : new(source.Interval.Min, cut);
                edge = moved with
                {
                    Interval = active,
                    StartVertex = lowRemoved ? corner : moved.StartVertex,
                    EndVertex = lowRemoved ? moved.EndVertex : corner,
                };
                if (GetRadialEdgeUses(id) is not [var a, var b] || a.Face == b.Face)
                    return false;
                return ClipGuide(a) && ClipGuide(b);

                bool FitsInset(RoundedInterval before, RoundedInterval after) => before.Magnitude <= budget
                    ? after.TightSubtract(before).TightSubtract(inset).Magnitude <= budget
                    : before.TightSubtract(after).TightSubtract(inset).Magnitude <= budget;

                bool ClipGuide(BrepEdgeUseReference use)
                {
                    if (!rows.TryGetValue(use.Face, out var row))
                        return false;
                    var loopId = GetFace(use.Face).Loops[use.LoopIndex];
                    var trim = loops[loopId.Index].GetTrim(use.TrimIndex);
                    var guide = trim.ParameterCurve is BoundedUvCurve bounded ? bounded.Source : trim.ParameterCurve;
                    var authored = guide.Evaluate(cut);
                    var uv = row.Through(authored);
                    var form = faces[use.Face.Index].NurbsForm;
                    if (!TryBoundMitredCrownRulingPoint(form, new(authored.X, authored.Y), foot.Point, budget) ||
                        !TryBoundMitredCrownRulingPoint(form, uv, foot.Point, budget) ||
                        !trims.TryAdd((use.Face, corner), uv))
                        return false;

                    // The support curve and both UV curves keep their original intrinsic clock.
                    var clipped = new BoundedUvCurve(guide, active);
                    var boundary = loops[loopId.Index];
                    var rewritten = Enumerable.Range(0, boundary.TrimCount).Select(boundary.GetTrim).ToArray();
                    rewritten[use.TrimIndex] = trim with { ParameterCurve = clipped };
                    loops[loopId.Index] = new(rewritten);
                    return true;
                }
            }
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return null;
        }
    }

    private bool TryBuildCrownFloorRail(BrepEdgeId id, Dictionary<BrepVertexId, BrepVertexId> corners,
        Dictionary<BrepFaceId, MitredCrownCutRow> rows, Dictionary<BrepVertexId, Point2d> floor,
        Dictionary<(BrepFaceId Face, BrepVertexId Corner), Point2d> trims, BrepVertex[] vertices, BrepLoop[] loops,
        BrepFace[] faces, double budget, out BrepEdge edge, out BSplineCurve2d cap)
    {
        edge = default;
        cap = null!;
        var old = GetEdge(id);
        if (!corners.TryGetValue(old.StartVertex!.Value, out var start) || !corners.TryGetValue(old.EndVertex!.Value, out var end) ||
            GetRadialEdgeUses(id) is not [var first, var last] || rows.ContainsKey(first.Face) == rows.ContainsKey(last.Face))
            return false;
        var owner = rows.ContainsKey(first.Face) ? first : last;
        var row = rows[owner.Face];
        if (!trims.TryGetValue((owner.Face, start), out var a) || !trims.TryGetValue((owner.Face, end), out var b) ||
            !floor.TryGetValue(start, out var capStart) || !floor.TryGetValue(end, out var capEnd))
            return false;

        var p = vertices[start.Index].Point;
        var q = vertices[end.Index].Point;
        var form = faces[owner.Face.Index].NurbsForm;
        var axialSpan = row.AngularU ? Math.Abs(b.Y - a.Y) : Math.Abs(b.X - a.X);
        if (!(axialSpan > 0 && p.OffsetFrom(q).Length > 16 * budget) ||
            !TryBoundMitredCrownRulingPoint(form, a, p, budget) || !TryBoundMitredCrownRulingPoint(form, b, q, budget))
            return false;

        // The recognized tensor net repeats each angular weight in both axial columns. A fixed angular row is
        // affine in the axial parameter, so the two certified endpoint differences bound the complete ruling.
        var (min, max) = (old.Interval.Min, old.Interval.Max);
        ReadOnlySpan<double> knots = [min, min, max, max];
        edge = (old with { Curve = BSplineCurve.FromControlNet(1, [p, q], knots), CurveLabel = null,
            StartVertex = start, EndVertex = end }).WithNativeCarrier(null);
        cap = new(1, [capStart, capEnd], knots);
        var loopId = GetFace(owner.Face).Loops[owner.LoopIndex];
        var loop = loops[loopId.Index];
        var rewritten = Enumerable.Range(0, loop.TrimCount).Select(loop.GetTrim).ToArray();
        rewritten[owner.TrimIndex] = rewritten[owner.TrimIndex] with { ParameterCurve = new BSplineCurve2d(1, [a, b], knots) };
        loops[loopId.Index] = new(rewritten);
        return true;
    }

    private static bool TryBoundMitredCrownRulingPoint(BSplineSurface form, Point2d uv, Point3d point, double budget) =>
        form.ActiveSurfaceBounds.Contains(uv) && SurfaceCertification.TryReadGapSurfaceJet(form, uv.X, uv.Y, 0, out var lift) &&
        (lift.Position - new RoundedVector3d(point)).ScaledLength().High <= budget;

    private static bool TryFindMitredCrownPlaneCut(ICurve3d curve, ParameterInterval domain, Frame3d frame, double level,
        double budget, out double parameter)
    {
        parameter = 0;
        if (curve.DomainStart != domain.Min || curve.DomainEnd != domain.Max || !(domain.Length > 0 && double.IsFinite(domain.Length)))
            return false;
        Span<RoundedInterval> heights = stackalloc RoundedInterval[3];
        switch (curve)
        {
            case BSplineCurve { Degree: 2, IsClamped: true, ControlPoints.Length: 3 } spline:
                for (var i = 0; i < heights.Length; i++)
                {
                    if (!spline.Weights.IsEmpty && !(spline.Weights[i] > 0))
                        return false;
                    heights[i] = Height(new(spline.ControlPoints[i]));
                }
                break;
            case HomogeneousBSplineCurve { Degree: 2, ControlPoints.Length: 3 } spline
                when spline.Knots is [var a, var b, var c, var d, var e, var f] && a == b && b == c && d == e && e == f:
                for (var i = 0; i < heights.Length; i++)
                {
                    var control = spline.ControlPoints[i];
                    if (!(control.Weight > 0))
                        return false;
                    heights[i] = Height(new RoundedVector3d(control.Numerator) / control.Weight);
                }
                break;
            default:
                return false;
        }

        // Positive projective weights preserve the signs of the three Bernstein plane coefficients.
        // Strictly opposite endpoints and a resolved middle coefficient give exactly one sign variation.
        var start = Sign(heights[0]);
        if (start == 0 || Sign(heights[2]) != -start || Sign(heights[1]) == 0)
            return false;
        var low = domain.Min;
        var high = domain.Max;
        for (var iteration = 0; iteration < 64; iteration++)
        {
            var middle = low + (high - low) / 2;
            if (!(low < middle && middle < high))
                break;
            var height = frame.ToLocal(curve.Evaluate(middle)).Z - level;
            if (Math.Sign(height) == start)
                low = middle;
            else
                high = middle;
        }
        parameter = low + (high - low) / 2;
        return domain.Min < parameter && parameter < domain.Max &&
            SurfaceCertification.TryReadGapCurveJet(curve, parameter, 0, SplineKnotSide.Right, out var root) &&
            Height(root.Position).Magnitude <= budget;

        RoundedInterval Height(RoundedVector3d point) => (point - new RoundedVector3d(frame.Origin))
            .Dot(new RoundedVector3d(frame.ZAxis)).TightSubtract(level);

        int Sign(RoundedInterval height) => height.Low > budget ? 1 : height.High < -budget ? -1 : 0;
    }
}
