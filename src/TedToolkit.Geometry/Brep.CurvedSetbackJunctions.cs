// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Covers retained round and fill endpoints after curved setback sewing.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal Brep WithCoveredCurvedSetbackJunctions(Brep retained, IReadOnlyList<BrepVertexId> survivingSourceVertices,
        ReadOnlySpan<BrepVertexId> vertexMap, double modelTolerance)
    {
        var budget = Math.Min(Tolerance, modelTolerance);
        if (!(budget > 0 && double.IsFinite(budget)))
            return this;

        var protectedVertices = new bool[_vertices.Length];
        var vertices = (BrepVertex[])_vertices.Clone();
        var changed = false;
        foreach (var survivor in survivingSourceVertices)
        {
            if ((uint)survivor.Index >= retained.Vertices.Length || (uint)survivor.Index >= vertexMap.Length)
                return this;
            var mapped = vertexMap[survivor.Index];
            var inherited = retained.GetVertex(survivor);
            if ((uint)mapped.Index >= vertices.Length || protectedVertices[mapped.Index] ||
                inherited.Point != vertices[mapped.Index].Point)
                return this;
            protectedVertices[mapped.Index] = true;
            changed |= inherited.Tolerance != vertices[mapped.Index].Tolerance || inherited.MassAttribute != vertices[mapped.Index].MassAttribute;
            vertices[mapped.Index] = inherited;
        }

        var extent = Bounds3d.Empty;
        foreach (var vertex in vertices)
        {
            if (!vertex.Point.IsFinite)
                return this;
            extent = extent.Include(vertex.Point);
        }
        var span = Math.Max(((RoundedInterval)extent.Max.X).TightSubtract(extent.Min.X).Low,
            Math.Max(((RoundedInterval)extent.Max.Y).TightSubtract(extent.Min.Y).Low,
                ((RoundedInterval)extent.Max.Z).TightSubtract(extent.Min.Z).Low));
        if (!(span > 0 && double.IsFinite(span)))
            return this;

        var gaps = new double[vertices.Length];
        try
        {
            for (var i = 0; i < _edges.Length; i++)
            {
                var edge = _edges[i];
                if (edge.StartVertex is not { } start || edge.EndVertex is not { } end)
                    return this;
                if (protectedVertices[start.Index] && protectedVertices[end.Index])
                    continue;
                if (GetRadialEdgeUses(new(i)) is not [var first, var second] ||
                    !Measure(first, new(i), start, end) || !Measure(second, new(i), start, end))
                    return this;
            }
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return this;
        }

        // The stored vertex zone is a diameter. Commit only after every new junction passed the same local cap.
        for (var i = 0; i < gaps.Length; i++)
        {
            var gap = gaps[i];
            if (gap == 0)
                continue;
            var zone = ((RoundedInterval)gap).TightMultiply(2).TightMultiply(1.1).High;
            if (!(zone <= budget))
                return this;
            if (zone > vertices[i].Tolerance)
            {
                vertices[i] = vertices[i] with { Tolerance = zone };
                changed = true;
            }
        }
        return changed ? new(vertices, _edges, _loops, _faces, _shells, _regions, _authoredRadialUses, tolerance: Tolerance) : this;

        bool Measure(BrepEdgeUseReference use, BrepEdgeId edge, BrepVertexId start, BrepVertexId end)
        {
            var face = GetFace(use.Face);
            var trim = GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
            if (trim.Edge != edge || trim.IsReversed != use.IsUpper || trim.ParameterCurve is not { } held ||
                face is { ProceduralBlend: not null } or { ProceduralSweep: not null } or { DraftedSurface: not null })
                return false;
            return MeasureEndpoint(start, atEnd: trim.IsReversed, held.DomainStart, SplineKnotSide.Right) &&
                MeasureEndpoint(end, atEnd: !trim.IsReversed, held.DomainEnd, SplineKnotSide.Left);

            bool MeasureEndpoint(BrepVertexId vertex, bool atEnd, double parameter, SplineKnotSide side)
            {
                if (protectedVertices[vertex.Index])
                    return true;
                if (GetEdgeUseVertexGap(use, atEnd) is not { FaceFoot: { } foot } sample || sample.Vertex != vertex ||
                    !TryBound(sample.VertexPoint, sample.EdgePoint, sample.EdgeDistance, out var spatial) ||
                    !TryBound(sample.VertexPoint, foot.Point, foot.Distance, out var projected))
                    return false;

                var uv = held.Evaluate(parameter, side);
                if (!uv.IsFinite || face.Plane is null && !face.Surface.ActiveSurfaceBounds.Contains(new Point2d(uv.X, uv.Y)))
                    return false;
                var lift = face.Plane?.Evaluate(uv.X, uv.Y) ?? face.Surface.Evaluate(uv.X, uv.Y);
                if (!TryBound(sample.VertexPoint, lift, 0, out var lifted))
                    return false;
                gaps[vertex.Index] = Math.Max(gaps[vertex.Index], Math.Max(spatial, Math.Max(projected, lifted)));
                return true;
            }
        }

        bool TryBound(Point3d vertex, Point3d witness, double reported, out double gap)
        {
            var scale = Math.Min(span, Math.Max(vertex.MaximumMagnitude, witness.MaximumMagnitude));
            var roundoff = ((RoundedInterval)scale).TightMultiply(CertifiedGeometry.Gamma(64)).Low;
            if (!CurveGapQueries.TryBoundPointDistance(vertex, witness, out gap) || !(reported >= 0 && double.IsFinite(reported)))
                return false;
            gap = Math.Max(gap, reported);
            return gap <= roundoff;
        }
    }
}
