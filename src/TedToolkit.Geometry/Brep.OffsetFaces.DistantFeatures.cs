// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the local support extension in offset/offset_faces.rs for the rectangular end in gallery #745.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private sealed record OffsetEndRectangle(PlanarSurface3d Plane, Vector3d Normal, BrepLoopId Loop,
        BrepVertexId[] Vertices, BrepEdgeId[] Edges);

    private Brep? TryExtendPlanarEndPastDistantFeatures(BrepFaceId selected, double distance, double tolerance,
        CancellationToken cancellationToken)
    {
        if (_faces.Length <= 6 || !_edges.Any(edge => !IsAffineBooleanEdge(edge.Curve)) ||
            _faces[selected.Index] is not { Plane: not null, Loops.Length: 1 })
            return null;

        try
        {
            var (_, resolution) = ReadPlanarCellFrame(distance, tolerance);
            if (!(distance > 8 * resolution) || ReadOffsetEndRectangle(selected, resolution) is not { } cap)
                return null;
            var walls = new Dictionary<BrepFaceId, OffsetEndRectangle>(4);
            foreach (var rim in cap.Edges)
            {
                var uses = GetRadialEdgeUses(rim);
                if (uses is not [var first, var second] || first.Face == second.Face ||
                    first.Face != selected && second.Face != selected)
                    return null;
                var side = first.Face == selected ? second.Face : first.Face;
                if (ReadOffsetEndRectangle(side, resolution) is not { } wall ||
                    !walls.TryAdd(side, wall) || !wall.Edges.Contains(rim) ||
                    Math.Abs(cap.Normal.Dot(wall.Normal)) > Math.ScaleB(1, -40))
                    return null;
            }

            var movedVertices = cap.Vertices.ToHashSet();
            var changes = cap.Edges.ToHashSet();
            var endPlane = new RoundedVector3d(cap.Plane.Origin);
            var normal = new RoundedVector3d(cap.Normal);
            var separation = 4 * Math.Max(tolerance, Tolerance);
            if (!double.IsFinite(separation))
                return null;
            for (var i = 0; i < _vertices.Length; i++)
            {
                var vertex = _vertices[i];
                if (!movedVertices.Contains(new(i)) && !StrictlyInward(new(vertex.Point), separation + vertex.Tolerance))
                    return null;
            }
            var rails = new HashSet<BrepVertexId>();
            for (var i = 0; i < _edges.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var id = new BrepEdgeId(i);
                if (changes.Contains(id))
                    continue;
                var edge = _edges[i];
                var startMoves = edge.StartVertex is { } start && movedVertices.Contains(start);
                var endMoves = edge.EndVertex is { } end && movedVertices.Contains(end);
                if (!startMoves && !endMoves)
                {
                    if (!HeldEdgeClearsEnd(edge))
                        return null;
                    continue;
                }
                if (startMoves == endMoves || edge.StartVertex is not { } from || edge.EndVertex is not { } to)
                    return null;
                var (near, far) = startMoves ? (from, to) : (to, from);
                var span = _vertices[far.Index].Point.OffsetFrom(_vertices[near.Index].Point);
                if (!rails.Add(near) || !StrictlyInward(new(_vertices[far.Index].Point), separation) ||
                    !(span.Dot(cap.Normal) < -resolution && span.Cross(cap.Normal).Length <= resolution))
                    return null;
                changes.Add(id);
            }

            if (rails.Count != 4 || walls.Values.Any(wall => wall.Edges.Count(changes.Contains) != 3))
                return null;
            foreach (var id in changes)
            {
                var uses = GetRadialEdgeUses(id);
                if (uses is not [var first, var second] || first.Face == second.Face ||
                    !IsChangedOuterUse(first, id) || !IsChangedOuterUse(second, id) ||
                    !TryBoundEdgeTrimGap(id, 4 * resolution, out _, cancellationToken))
                    return null;
            }

            for (var i = 0; i < _faces.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var id = new BrepFaceId(i);
                if (id == selected)
                    continue;
                var face = _faces[i];
                if (!HasOrdinaryOffsetSupport(face))
                    return null;
                if (walls.TryGetValue(id, out var wall))
                {
                    foreach (var hole in face.Loops[1..])
                        if (!HeldLoopClearsEnd(GetLoop(hole), wall.Plane, separation + face.Tolerance))
                            return null;
                }
                else
                {
                    // Cartesian spline controls with positive weights bound every retained point of the modeled face.
                    foreach (var control in face.Surface.ControlPoints)
                        if (!StrictlyInward(new(control), separation + face.Tolerance))
                            return null;
                }
            }

            if (!CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid)
                return null;

            var move = cap.Normal.Scale(distance);
            var vertices = (BrepVertex[])_vertices.Clone();
            var loops = (BrepLoop[])_loops.Clone();
            var edges = (BrepEdge[])_edges.Clone();
            var faces = (BrepFace[])_faces.Clone();
            foreach (var vertex in movedVertices)
            {
                var before = vertices[vertex.Index];
                var after = before.Point.Along(move, 1);
                if (!after.IsFinite || after.OffsetFrom(before.Point).Subtract(move).Length > resolution)
                    return null;
                vertices[vertex.Index] = before with { Point = after };
            }
            foreach (var id in changes)
            {
                var before = edges[id.Index];
                var start = vertices[before.StartVertex!.Value.Index].Point;
                var end = vertices[before.EndVertex!.Value.Index].Point;
                var line = new LineSegment3d(start, end);
                var replacement = before.Curve is LineSegment3d ? (ICurve3d)line : line.ToBSplineCurve().Reparameterize(before.Interval);
                edges[id.Index] = (before with { Curve = replacement }).WithNativeCarrier(before.IsNativeBareLine);
            }

            var movedPlane = MapPlane(Transform3d.Identity.Translate(move), cap.Plane);
            if (movedPlane.Origin.OffsetFrom(cap.Plane.Origin).Subtract(move).Length > resolution)
                return null;
            var capFace = _faces[selected.Index];
            faces[selected.Index] = new BrepFace(movedPlane, capFace.ModeledDomain!.Value, capFace.Loops.ToArray(),
                capFace.FirstSideIsReversed, capFace.MassAttribute).WithTolerance(capFace.Tolerance);
            foreach (var (id, wall) in walls)
                if (!WriteWallOuter(id, wall))
                    return null;

            var result = new Brep(vertices, edges, loops, faces, _shells, _regions, _authoredRadialUses, tolerance: Tolerance);
            foreach (var id in changes)
                if (!result.TryBoundEdgeTrimGap(id, 4 * resolution, out _, cancellationToken))
                    return null;
            return result.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid ? result : null;

            bool IsChangedOuterUse(BrepEdgeUseReference use, BrepEdgeId edge) => use.LoopIndex == 0 &&
                (use.Face == selected ? cap.Edges : walls.GetValueOrDefault(use.Face)?.Edges) is { } outer &&
                (uint)use.TrimIndex < (uint)outer.Length && outer[use.TrimIndex] == edge;

            bool StrictlyInward(RoundedVector3d point, double margin) => point.IsFinite &&
                (point - endPlane).Dot(normal).High < -margin;

            bool HeldEdgeClearsEnd(BrepEdge edge)
            {
                if (edge.Curve is not (BSplineCurve or LineSegment3d) ||
                    BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval) is not { } spline)
                    return false;
                var margin = separation + edge.Tolerance;
                foreach (var control in spline.ControlPoints)
                    if (!StrictlyInward(new(control), margin))
                        return false;
                return true;
            }

            bool HeldLoopClearsEnd(BrepLoop loop, PlanarSurface3d plane, double margin)
            {
                if (loop.TrimCount == 0 || loop.TrimCount != loop.Edges.Length)
                    return false;
                foreach (var use in loop.Edges)
                {
                    var uv = use.ParameterCurve;
                    if (BrepCurveGeometry.ReadExactAffineSpline(uv, new(uv.DomainStart, uv.DomainEnd)) is not { } spline)
                        return false;
                    foreach (var control in spline.ControlPoints)
                        if (!StrictlyInward(new RoundedVector3d(plane.Origin) + new RoundedVector3d(plane.AxisU) * control.X +
                                new RoundedVector3d(plane.AxisV) * control.Y, margin))
                            return false;
                }
                return true;
            }

            bool WriteWallOuter(BrepFaceId id, OffsetEndRectangle old)
            {
                var face = _faces[id.Index];
                var chart = old.Plane;
                var originalDomain = face.ModeledDomain!.Value;
                var domain = originalDomain;
                var loop = _loops[old.Loop.Index];
                var trims = new BrepTrim[4];
                for (var i = 0; i < trims.Length; i++)
                {
                    var trim = loop.GetTrim(i);
                    var edgeId = old.Edges[i];
                    if (changes.Contains(edgeId))
                    {
                        var edge = edges[edgeId.Index];
                        var a = vertices[edge.StartVertex!.Value.Index].Point;
                        var b = vertices[edge.EndVertex!.Value.Index].Point;
                        var first = chart.GetParameters(a);
                        var last = chart.GetParameters(b);
                        if (!(chart.Evaluate(first.X, first.Y).OffsetFrom(a).Length <= resolution &&
                              chart.Evaluate(last.X, last.Y).OffsetFrom(b).Length <= resolution))
                            return false;
                        domain = domain.Include(first).Include(last);
                        var uv = new LineSegment3d(new(first.X, first.Y, 0), new(last.X, last.Y, 0));
                        trim = trim with { ParameterCurve = uv.ToBSplineCurve().Reparameterize(edge.Interval) };
                    }
                    trims[i] = trim;
                }
                loops[old.Loop.Index] = new(trims);
                if (domain != originalDomain)
                    faces[id.Index] = new BrepFace(chart, domain, face.Loops.ToArray(), face.FirstSideIsReversed, face.MassAttribute)
                        .WithTolerance(face.Tolerance);
                return true;
            }
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return null;
        }
    }

    private OffsetEndRectangle? ReadOffsetEndRectangle(BrepFaceId id, double resolution)
    {
        var face = GetFace(id);
        if (face is not { Plane: { } plane, ModeledDomain: not null } || face.Loops.IsEmpty ||
            !HasOrdinaryOffsetSupport(face) || !plane.AxisU.Cross(plane.AxisV).TryNormalizeDirection(out var normal))
            return null;
        if (ReadOutwardFaceUse(id).IsReversed)
            normal = normal.Scale(-1);
        var loopId = face.Loops[0];
        var loop = GetLoop(loopId);
        if (loop.TrimCount != 4 || loop.Edges.Length != 4)
            return null;

        var edges = new BrepEdgeId[4];
        var corners = new BrepVertexId[4];
        Span<BrepVertexId> ends = stackalloc BrepVertexId[4];
        for (var i = 0; i < edges.Length; i++)
        {
            var use = loop.Edges[i];
            var edge = GetEdge(use.Edge);
            if (edge is not { StartVertex: { } start, EndVertex: { } end, CurveLabel: null } || start == end ||
                edge.Curve is not (BSplineCurve or LineSegment3d) || !IsAffineBooleanEdge(edge.Curve) ||
                !(edge.Interval.Length > 0 && double.IsFinite(edge.Interval.Length)) ||
                (edge.Curve is LineSegment3d && edge.Interval != new ParameterInterval(0, 1)) ||
                use.ParameterCurve.DomainStart != edge.Interval.Min || use.ParameterCurve.DomainEnd != edge.Interval.Max ||
                BrepCurveGeometry.ReadExactAffineSpline(use.ParameterCurve, edge.Interval) is not { } uv || !IsAffineBooleanEdge(uv) ||
                !EndpointAgrees(SplineKnotSide.Right, edge.Interval.Min, start) ||
                !EndpointAgrees(SplineKnotSide.Left, edge.Interval.Max, end))
                return null;
            edges[i] = use.Edge;
            (corners[i], ends[i]) = use.IsReversed ? (end, start) : (start, end);

            bool EndpointAgrees(SplineKnotSide side, double parameter, BrepVertexId vertex)
            {
                var held = GetVertex(vertex).Point;
                var spatial = edge.Curve.Evaluate(parameter, side);
                var trim = use.ParameterCurve.Evaluate(parameter, side);
                return spatial.OffsetFrom(held).Length <= resolution &&
                    plane.Evaluate(trim.X, trim.Y).OffsetFrom(held).Length <= resolution;
            }
        }

        var origin = GetVertex(corners[0]).Point;
        var side0 = GetVertex(corners[1]).Point.OffsetFrom(origin);
        var side1 = GetVertex(corners[3]).Point.OffsetFrom(origin);
        var opposite = GetVertex(corners[2]).Point;
        if (corners.Distinct().Count() != 4 || edges.Distinct().Count() != 4 ||
            !(side0.Length > resolution && side1.Length > resolution) ||
            !side0.TryNormalizeDirection(out var direction) || Math.Abs(direction.Dot(side1)) > resolution ||
            opposite.OffsetFrom(origin).Subtract(side0).Subtract(side1).Length > resolution ||
            Math.Abs(normal.Dot(side0)) > resolution || Math.Abs(normal.Dot(side1)) > resolution)
            return null;
        for (var i = 0; i < ends.Length; i++)
            if (ends[i] != corners[(i + 1) % corners.Length])
                return null;
        return new(plane, normal, loopId, corners, edges);
    }

    private static bool HasOrdinaryOffsetSupport(BrepFace face) => face.SurfaceLabel is null &&
        face.ProceduralBlend is null && face.ProceduralSweep is null && face.ScrewSweepDefinition is null && face.DraftedSurface is null;
}
