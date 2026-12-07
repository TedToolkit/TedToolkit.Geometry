// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the bounded overlap and incidence certificate in solidcore/src/offset/offset_executive/spurs.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private sealed record PlanarSpurSpan(BrepTrim Trim, ParameterInterval Interval, Point3d[] Points)
    {
        public Point3d Start => Points[0];
        public Point3d End => Points[^1];
    }

    /// <summary>Removes one pair of oppositely traversed overlapping straight spans from a planar sheet.</summary>
    /// <param name="body">The repaired sheet on success. Otherwise, the input snapshot.</param>
    /// <param name="cancellationToken">Cancels overlap detection and boundary reconstruction.</param>
    /// <returns>True when the remaining spans form one unambiguous closed boundary with matching spatial and UV parameters.</returns>
    /// <remarks>The sheet must have a single face and a single loop. Curved sections retain their original parameters.
    /// The crossing check compares chords through five samples on each retained span.</remarks>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public bool TryRemovePlanarBoundarySpur(out Brep body, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        body = this;
        if (_faces.Length != 1 || _shells.Length != 1 || _regions.Length != 1 || !_regions[0].IsExterior ||
            !_shells[0].WireEdges.IsEmpty || _shells[0].Vertex is not null ||
            _faces[0].Plane is not { } plane || _faces[0].Loops.Length != 1)
            return false;
        var face = _faces[0];
        var loop = GetLoop(face.Loops[0]);
        if (loop.Vertex is not null || loop.TrimCount != loop.Edges.Length)
            return false;
        var uses = loop.Edges.ToArray();
        (int First, ParameterInterval FirstCut, int Other, ParameterInterval OtherCut)? overlap = null;
        try
        {
            for (var i = 0; i < uses.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                for (var j = i + 1; j < uses.Length; j++)
                {
                    if (ReadPlanarSpurOverlap(uses[i], uses[j]) is not { } cut)
                        continue;
                    if (overlap.HasValue)
                        return false;
                    overlap = (i, cut.First, j, cut.Other);
                }
            }
            if (overlap is not { } found)
                return false;
            var retained = new List<PlanarSpurSpan>();
            for (var i = 0; i < uses.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var trim = loop.GetTrim(i);
                var interval = GetEdge(uses[i].Edge).Interval;
                var cut = i == found.First ? found.FirstCut : i == found.Other ? found.OtherCut : (ParameterInterval?)null;
                if (cut is not { } removed)
                    retained.Add(ReadPlanarSpurSpan(trim, interval));
                else
                {
                    if (interval.Min < removed.Min)
                        retained.Add(ReadPlanarSpurSpan(trim, new(interval.Min, removed.Min)));
                    if (removed.Max < interval.Max)
                        retained.Add(ReadPlanarSpurSpan(trim, new(removed.Max, interval.Max)));
                }
            }
            if (ReadPlanarSpurCycle(retained, cancellationToken) is not { } chain ||
                RebuildPlanarSpurFace(face, plane, chain, cancellationToken) is not { } repaired)
                return false;
            body = repaired;
            return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return false;
        }
    }

    private (ParameterInterval First, ParameterInterval Other)? ReadPlanarSpurOverlap(BrepEdgeUse first, BrepEdgeUse other)
    {
        var a = GetEdge(first.Edge);
        var b = GetEdge(other.Edge);
        if (first.Edge == other.Edge || !IsAffineBooleanEdge(a.Curve) || !IsAffineBooleanEdge(b.Curve))
            return null;
        var start = a.Curve.Evaluate(a.Interval.Min);
        var axis = a.Curve.Evaluate(a.Interval.Max).OffsetFrom(start);
        var b0 = b.Curve.Evaluate(b.Interval.Min);
        var b1 = b.Curve.Evaluate(b.Interval.Max);
        if (!axis.TryNormalizeDirection(out var unit) || !b1.OffsetFrom(b0).TryNormalizeDirection(out var otherUnit) ||
            unit.Cross(otherUnit).Length > CertifiedGeometry.Gamma(64) ||
            (unit.Dot(otherUnit) > 0) == (first.IsReversed == other.IsReversed))
            return null;
        var length = axis.Length;
        var from = b0.OffsetFrom(start).Dot(unit);
        var to = b1.OffsetFrom(start).Dot(unit);
        var lower = Math.Max(0, Math.Min(from, to));
        var upper = Math.Min(length, Math.Max(from, to));
        if (!(lower < upper && double.IsFinite(length) && double.IsFinite(to - from) && from != to))
            return null;
        var a0 = a.Interval.Evaluate(lower / length);
        var a1 = a.Interval.Evaluate(upper / length);
        var c0 = b.Interval.Evaluate(Math.Clamp((lower - from) / (to - from), 0, 1));
        var c1 = b.Interval.Evaluate(Math.Clamp((upper - from) / (to - from), 0, 1));
        return a0 < a1 && c0 != c1 && PlanarSpurPointsCoincide(a.Curve.Evaluate(a0), b.Curve.Evaluate(c0)) &&
            PlanarSpurPointsCoincide(a.Curve.Evaluate(a1), b.Curve.Evaluate(c1))
            ? (new(a0, a1), new(c0, c1)) : null;
    }

    private PlanarSpurSpan ReadPlanarSpurSpan(BrepTrim trim, ParameterInterval interval)
    {
        var curve = GetEdge(trim.Edge!.Value).Curve;
        var points = new Point3d[5];
        for (var i = 0; i < points.Length; i++)
            points[trim.IsReversed ? points.Length - 1 - i : i] = curve.Evaluate(interval.Evaluate(i / 4d));
        return new(trim, interval, points);
    }

    private PlanarSpurSpan[]? ReadPlanarSpurCycle(List<PlanarSpurSpan> pool, CancellationToken cancellationToken)
    {
        if (pool.Count < 2)
            return null;
        var chain = new PlanarSpurSpan[pool.Count];
        chain[0] = pool[^1];
        pool.RemoveAt(pool.Count - 1);
        for (var i = 1; i < chain.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var next = -1;
            for (var j = 0; j < pool.Count; j++)
            {
                if (!PlanarSpurPointsCoincide(chain[i - 1].End, pool[j].Start))
                    continue;
                if (next >= 0)
                    return null;
                next = j;
            }
            if (next < 0)
                return null;
            chain[i] = pool[next];
            pool.RemoveAt(next);
        }
        if (!PlanarSpurPointsCoincide(chain[^1].End, chain[0].Start))
            return null;
        for (var i = 0; i < chain.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            for (var j = i + 2; j < chain.Length; j++)
                if ((i != 0 || j != chain.Length - 1) && PlanarSpurSpansTouch(chain[i], chain[j]))
                    return null;
        }
        return chain;
    }

    private Brep? RebuildPlanarSpurFace(BrepFace face, PlanarSurface3d plane, PlanarSpurSpan[] chain,
        CancellationToken cancellationToken)
    {
        var vertices = new BrepVertex[chain.Length];
        var edges = new BrepEdge[chain.Length];
        var trims = new BrepTrim[chain.Length];
        for (var i = 0; i < chain.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var span = chain[i];
            var source = GetEdge(span.Trim.Edge!.Value);
            var uv = span.Trim.ParameterCurve;
            var interval = span.Interval;
            if (!source.Interval.HasSameBounds(uv.DomainStart, uv.DomainEnd) ||
                BrepCurveGeometry.ReadExactAffineSpline(uv, interval) is not { } clippedUv)
                return null;
            for (var j = 0; j < 5; j++)
            {
                var point = uv.Evaluate(interval.Evaluate(j / 4d));
                if (!PlanarSpurPointsCoincide(plane.Evaluate(point.X, point.Y), span.Points[span.Trim.IsReversed ? 4 - j : j]))
                    return null;
            }
            var next = (i + 1) % chain.Length;
            var start = new BrepVertexId(i);
            var end = new BrepVertexId(next);
            if (span.Trim.IsReversed)
                (start, end) = (end, start);
            var previous = chain[(i + chain.Length - 1) % chain.Length];
            var priorEdge = GetEdge(previous.Trim.Edge!.Value);
            var oldStart = span.Trim.IsReversed ? source.EndVertex : source.StartVertex;
            var oldEnd = previous.Trim.IsReversed ? priorEdge.StartVertex : priorEdge.EndVertex;
            var vertex = ReadSpurVertex(oldStart, span.Start) ?? ReadSpurVertex(oldEnd, span.Start) ?? new(span.Start);
            var gap = previous.End.OffsetFrom(span.Start).Length;
            vertices[i] = vertex with { Point = span.Start, Tolerance = Math.Max(gap, vertex.Tolerance) };
            edges[i] = source with { Interval = interval, StartVertex = start, EndVertex = end };
            trims[i] = new(new(i), null, span.Trim.IsReversed, clippedUv);
        }
        var body = new Brep(vertices, edges, [new(trims)], [face.WithLoops([new(0)])], _shells, _regions, Tolerance);
        return body.CheckTopology(cancellationToken).Length == 0 ? body : null;
    }

    private BrepVertex? ReadSpurVertex(BrepVertexId? id, Point3d point)
    {
        if (id is { } vertex && PlanarSpurPointsCoincide(GetVertex(vertex).Point, point))
            return GetVertex(vertex);
        return null;
    }

    private bool PlanarSpurPointsCoincide(Point3d first, Point3d second)
    {
        var scale = CertifiedGeometry.Gamma(64) * (Math.Abs(first.X) + Math.Abs(first.Y) + Math.Abs(first.Z) +
            Math.Abs(second.X) + Math.Abs(second.Y) + Math.Abs(second.Z));
        return double.IsFinite(scale) && first.OffsetFrom(second).Length <= Math.Min(Tolerance, scale);
    }

    private bool PlanarSpurSpansTouch(PlanarSpurSpan first, PlanarSpurSpan other)
    {
        for (var a = 1; a < first.Points.Length; a++)
            for (var b = 1; b < other.Points.Length; b++)
                if (PlanarSpurSegmentsTouch(first.Points[a - 1], first.Points[a], other.Points[b - 1], other.Points[b]))
                    return true;
        return false;
    }

    private bool PlanarSpurSegmentsTouch(Point3d p, Point3d q, Point3d a, Point3d b)
    {
        var r = q.OffsetFrom(p);
        var s = b.OffsetFrom(a);
        var w = a.OffsetFrom(p);
        var n = r.Cross(s);
        var nn = n.Dot(n);
        var rr = r.Dot(r);
        if (rr == 0 || !double.IsFinite(nn))
            return false;
        if (nn <= CertifiedGeometry.Gamma(64) * rr * s.Dot(s))
        {
            var limit = Tolerance * Tolerance * rr;
            var v = b.OffsetFrom(p);
            if (w.Cross(r).LengthSquared > limit || v.Cross(r).LengthSquared > limit)
                return false;
            var first = w.Dot(r);
            var last = v.Dot(r);
            return Math.Max(0, Math.Min(first, last)) <= Math.Min(rr, Math.Max(first, last));
        }
        var t = w.Cross(s).Dot(n);
        var u = w.Cross(r).Dot(n);
        return t >= 0 && t <= nn && u >= 0 && u <= nn;
    }
}
