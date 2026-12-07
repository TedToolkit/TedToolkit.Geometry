// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the face rebuild in topology/brep/trim_extend.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private BrepPlanarTrimExtension BuildPlanarTrimExtension(BrepFace source, PlanarSurface3d plane, double distance,
        PlanarTrimUse[][] boundaries, CancellationToken cancellationToken)
    {
        var vertices = new List<BrepVertex>();
        var edges = new List<BrepEdge>();
        var loops = new BrepLoop[boundaries.Length];
        var map = ImmutableArray.CreateBuilder<BrepTrimEdgeContinuation>();
        var added = ImmutableArray.CreateBuilder<BrepEdgeId>();
        var oldVertices = new Dictionary<BrepVertexId, BrepVertexId>();
        var original = source.Surface.ActiveSurfaceBounds;
        var uSpan = plane.AxisU.Cross(plane.AxisV).Length;
        var uGrow = distance * (plane.AxisV.Length / uSpan);
        var vGrow = distance * (plane.AxisU.Length / uSpan);
        var bounds = new Bounds2d(original.Min.X - uGrow, original.Min.Y - vGrow, original.Max.X + uGrow, original.Max.Y + vGrow);

        for (var l = 0; l < loops.Length; l++)
        {
            var boundary = boundaries[l];
            var corners = new BrepVertexId[boundary.Length];
            for (var i = 0; i < boundary.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var current = boundary[i];
                var previous = boundary[(i + boundary.Length - 1) % boundary.Length];
                var start = current.Point(false);
                var end = previous.Point(true);
                var allowance = Math.Max(Tolerance, Math.Max(current.Edge.Tolerance, previous.Edge.Tolerance));
                var a = current.Vertex(false);
                var b = previous.Vertex(true);
                if (!(start.OffsetFrom(end).Length <= allowance) || a.HasValue && b.HasValue && a != b)
                    throw new NotSupportedException("Consecutive trims do not share a corner within tolerance.");
                var old = a ?? b;
                if (old is { } saved && oldVertices.TryGetValue(saved, out corners[i]))
                    continue;
                var vertex = old is { } id ? GetVertex(id) : new BrepVertex(start);
                corners[i] = new(vertices.Count);
                vertices.Add(vertex);
                if (old is { } previousVertex)
                    oldVertices.Add(previousVertex, corners[i]);
                bounds = bounds.Include(plane.GetParameters(vertex.Point));
            }

            var uses = new BrepEdgeUse[boundary.Length];
            for (var i = 0; i < boundary.Length; i++)
            {
                var current = boundary[i];
                var start = corners[i];
                var end = corners[(i + 1) % corners.Length];
                var edge = current.Edge with
                {
                    StartVertex = current.Reversed ? end : start,
                    EndVertex = current.Reversed ? start : end,
                };
                var uv = current.Uv ?? SurfaceParameterCurves.OnPlane(plane, edge.Curve, edge.Interval) as ICurve3d
                    ?? throw new NotSupportedException("The moved edge has no planar trim representation.");
                var edgeId = new BrepEdgeId(edges.Count);
                edges.Add(edge);
                uses[i] = new(edgeId, current.Reversed, uv);
                if (current.Source is { } oldEdge)
                    map.Add(new(oldEdge, edgeId));
                else
                    added.Add(edgeId);
            }
            loops[l] = new(uses);
        }

        var uMargin = .01 * bounds.Width;
        var vMargin = .01 * bounds.Height;
        var domain = new Bounds2d(bounds.Min.X - uMargin, bounds.Min.Y - vMargin, bounds.Max.X + uMargin, bounds.Max.Y + vMargin);
        var face = new BrepFace(plane, domain, Enumerable.Range(0, loops.Length).Select(i => new BrepLoopId(i)).ToArray(),
            source.FirstSideIsReversed, source.MassAttribute);
        var sheet = new Brep(vertices.ToArray(), edges.ToArray(), loops, [face],
            [new(new(0), [new(new(0), source.FirstSideIsReversed), new(new(0), !source.FirstSideIsReversed)])],
            [new(true, [new(0)])], Tolerance);
        if (sheet.CheckTopology(cancellationToken).Length != 0 ||
            sheet.CheckFaceLoops(new(0), checkIntersections: true, cancellationToken).Length != 0 ||
            sheet.GetFaceLoopOrientation(new(0), new(0), cancellationToken) != BrepLoopOrientation.Counterclockwise ||
            !OuterTrimIsSimple(boundaries[0], cancellationToken))
            throw new NotSupportedException("The extended face has invalid or intersecting boundaries.");
        return new(sheet, new(0), map.ToImmutable(), added.ToImmutable());
    }

    private bool OuterTrimIsSimple(PlanarTrimUse[] boundary, CancellationToken cancellationToken)
    {
        var forms = Array.ConvertAll(boundary, use => ExactCurveSplineForm.Read(use.Edge.Curve, use.Edge.Interval));
        for (var i = 0; i < boundary.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (boundary[i].Uv is not null || forms[i] is not { } first)
                continue;
            var firstStart = boundary[i].Point(false);
            var firstEnd = boundary[i].Point(true);
            if (!IsStraightTrim(boundary[i].Edge))
            {
                var self = first.Spline.IntersectSelf(Tolerance, first.Domain);
                var low = boundary[i].Reversed ? firstEnd : firstStart;
                var high = boundary[i].Reversed ? firstStart : firstEnd;
                if (HasOverlap(self) || self.Points.Any(p => low.OffsetFrom(p.FirstPoint).Length > Tolerance ||
                                                             high.OffsetFrom(p.SecondPoint).Length > Tolerance))
                    return false;
            }
            for (var j = 0; j < boundary.Length; j++)
            {
                if (i == j || j < i && boundary[j].Uv is null || forms[j] is not { } second)
                    continue;
                var intersections = first.Spline.IntersectCurve(second.Spline, Tolerance, first.Domain, second.Domain);
                if (HasOverlap(intersections))
                    return false;
                var before = (j + 1) % boundary.Length == i;
                var after = (i + 1) % boundary.Length == j;
                foreach (var contact in intersections.Points)
                    if (!(before && contact.FirstPoint.OffsetFrom(firstStart).Length <= Tolerance ||
                          after && contact.FirstPoint.OffsetFrom(firstEnd).Length <= Tolerance))
                        return false;
            }
        }
        return true;

        static bool HasOverlap(SplineCurveIntersections hit) => hit.LinearOverlaps.Length != 0 || hit.CurvedOverlaps.Length != 0;
    }
}
