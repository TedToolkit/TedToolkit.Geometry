// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the seam run-on and tangent chain selection in SolidCore's fillet executive.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private readonly record struct ChamferWedge(BrepEdgeId Edge, BrepFaceId First, BrepFaceId Second, ChamferSize Size,
        double Wedge, bool BetweenPlanes);

    private List<BrepEdgeId>?[] IndexChamferVertices(CancellationToken cancellationToken)
    {
        var adjacent = new List<BrepEdgeId>?[Vertices.Length];
        for (var i = 0; i < Edges.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var (start, end) = (Edges[i].StartVertex, Edges[i].EndVertex);
            if (start is { } first)
                (adjacent[first.Index] ??= []).Add(new(i));
            if (end is { } last && last != start)
                (adjacent[last.Index] ??= []).Add(new(i));
        }
        return adjacent;
    }

    private bool TryFindChamferSeamContinuation(ChamferWedge source, BrepVertexId vertex, List<BrepEdgeId>?[] adjacent,
        double tangency, out BrepEdgeId continuation)
    {
        continuation = default;
        if (adjacent[vertex.Index] is not { Count: 3 } incident)
            return false;
        var foundSeam = false;
        BrepEdgeId? next = null;
        foreach (var id in incident)
        {
            if (id == source.Edge)
                continue;
            var uses = GetRadialEdgeUses(id);
            if (uses.Length != 2)
                return false;
            var (a, b) = (uses[0].Face, uses[1].Face);
            if (a == b && (a == source.First || a == source.Second))
                foundSeam = true;
            else if (a == source.First && b == source.Second || a == source.Second && b == source.First)
                next = id;
        }
        if (!foundSeam || next is not { } candidate ||
            !TryGetEdgeTurn(source.Edge, candidate, vertex, out var turn) || turn >= tangency)
            return false;
        continuation = candidate;
        return true;
    }

    private int[] BuildChamferChains(List<ChamferWedge> entries, Dictionary<BrepEdgeId, int> picks, List<BrepEdgeId>?[] adjacent,
        double tangency, CancellationToken cancellationToken)
    {
        var chains = Enumerable.Range(0, entries.Count).ToArray();
        var convexities = new Dictionary<(BrepEdgeId Edge, BrepVertexId Vertex), bool?>();
        for (var i = 0; i < entries.Count; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var item = entries[i];
            var edge = GetEdge(item.Edge);
            if (edge.StartVertex != edge.EndVertex)
            {
                JoinAt(i, item, edge.StartVertex);
                JoinAt(i, item, edge.EndVertex);
            }
        }
        for (var i = 0; i < chains.Length; i++)
            chains[i] = Root(i);
        return chains;

        void JoinAt(int index, ChamferWedge item, BrepVertexId? endpoint)
        {
            if (endpoint is not { } vertex || adjacent[vertex.Index] is not { } incident)
                return;
            foreach (var id in incident)
            {
                if (!picks.TryGetValue(id, out var otherIndex) || otherIndex <= index || Root(index) == Root(otherIndex))
                    continue;
                var other = entries[otherIndex];
                if (item.First != other.First && item.First != other.Second && item.Second != other.First && item.Second != other.Second ||
                    !TryGetEdgeTurn(item.Edge, id, vertex, out var turn) || turn >= tangency)
                    continue;
                if (TryFindChamferSeamContinuation(item, vertex, adjacent, tangency, out var across) && across == id ||
                    SameConvexity(item.Edge, id, vertex))
                    chains[Root(otherIndex)] = Root(index);
            }
        }

        bool SameConvexity(BrepEdgeId first, BrepEdgeId second, BrepVertexId vertex)
        {
            var a = Convexity(first, vertex);
            var b = Convexity(second, vertex);
            if (a.HasValue && b.HasValue)
                return a == b;
            return a.HasValue != b.HasValue && IsManifoldSolid && GetMaterialCensus() == (1, 0) &&
                TryReadSharpChamferMaterialSector(first, vertex, tangency, cancellationToken, out var firstSector) &&
                TryReadSharpChamferMaterialSector(second, vertex, tangency, cancellationToken, out var secondSector) &&
                firstSector == secondSector && firstSector == (a ?? b);
        }

        int Root(int index)
        {
            while (chains[index] != index)
            {
                chains[index] = chains[chains[index]];
                index = chains[index];
            }
            return index;
        }

        bool? Convexity(BrepEdgeId edge, BrepVertexId vertex)
        {
            if (!convexities.TryGetValue((edge, vertex), out var value))
            {
                value = GetEdgeConvexityAtVertex(edge, vertex, tangency);
                convexities.Add((edge, vertex), value);
            }
            return value;
        }
    }

    private bool TryReadSharpChamferMaterialSector(BrepEdgeId id, BrepVertexId vertex, double tangency,
        CancellationToken token, out bool convex)
    {
        convex = default;
        var edge = GetEdge(id);
        var atStart = edge.StartVertex == vertex;
        if (edge.StartVertex == edge.EndVertex || !atStart && edge.EndVertex != vertex ||
            GetRadialEdgeUses(id) is not [var first, var second] || first.Face == second.Face ||
            !TryReadRadialFaceSides(first.Face, second.Face, out var sideA, out var sideB, requireMaterial: true))
            return false;
        try
        {
            token.ThrowIfCancellationRequested();
            var station = atStart ? edge.Interval.Min : edge.Interval.Max;
            var side = atStart ? SplineKnotSide.Right : SplineKnotSide.Left;
            var point = GetVertex(vertex).Point;
            var reach = Math.Min(Tolerance / 16, Math.BitIncrement(CertifiedGeometry.Gamma(256) * Math.Max(1, point.MaximumMagnitude)));
            if (!(reach > 0) || !IsSameContact(edge.Curve.Evaluate(station, side)) ||
                !ReadNormal(first, sideA, out var a) || !ReadNormal(second, sideB, out var b) ||
                !(LowerNormalAngle(a, b) > tangency) ||
                !CertifiedCurveSegments.TryRead(edge.Curve, edge.Interval, reversed: !atStart, subdivisionDepth: 0, out var spans) ||
                spans[0] is not [var end, var next, ..])
                return false;

            // The first two controls of the leaving Bézier span determine the actual
            // one-sided tangent. The denominator, degree and span scaling are positive.
            var leaving = new RoundedVector3d(next.X, next.Y, next.Z) * end.Weight -
                new RoundedVector3d(end.X, end.Y, end.Z) * next.Weight;
            var reverseTangent = !atStart ^ second.IsUpper ^ sideB.IsReversed;
            var tangent = reverseTangent ? leaving * -1 : leaving;
            var sector = b.Cross(tangent).Dot(a);
            convex = sector.Low > 0;
            return sector.IsFinite && (convex || sector.High < 0);

            bool ReadNormal(BrepEdgeUseReference use, BrepFaceUse faceUse, out RoundedVector3d normal)
            {
                normal = default;
                var face = GetFace(use.Face);
                var trim = GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
                if (trim.Edge != id || trim.ParameterCurve is not { } parameter ||
                    !edge.Interval.HasSameBounds(parameter.DomainStart, parameter.DomainEnd))
                    return false;
                var domain = face.ModeledDomain ?? face.Surface.ActiveSurfaceBounds;
                var uv = parameter.Evaluate(station, side);
                if (!OnFace(uv))
                    return false;
                if (TryEncloseEdgeEndNormal(use, faceUse.IsReversed, atStart, edge.Tolerance, out normal))
                    return true;

                // A restricted rational trim may defeat the generic point enclosure at
                // its natural end. A clamped source supplies that one-sided UV exactly.
                if (face is { ProceduralBlend: not null } or { ProceduralSweep: not null } or { DraftedSurface: not null } ||
                    face.Plane is null && !AffineSurfaceChart.TryCreate(face.Surface, out _) ||
                    parameter is not BoundedUvCurve { Source: BSplineCurve { IsClamped: true } spline } ||
                    station != (atStart ? spline.DomainStart : spline.DomainEnd))
                    return false;
                var endpoint = spline.ControlPoints[atStart ? 0 : ^1];
                return endpoint == uv && SurfaceCertification.TryEncloseNormal((ISurface3d?)face.Plane ?? face.Surface,
                    endpoint.X, endpoint.Y, faceUse.IsReversed, out normal);

                bool OnFace(Point3d parameterPoint) => parameterPoint.IsFinite && parameterPoint.Z == 0 &&
                    domain.Contains(new Point2d(parameterPoint.X, parameterPoint.Y)) &&
                    IsSameContact(face.Plane?.Evaluate(parameterPoint.X, parameterPoint.Y) ??
                        face.Surface.Evaluate(parameterPoint.X, parameterPoint.Y));
            }

            bool IsSameContact(Point3d candidate) => CurveGapQueries.TryBoundPointDistance(candidate, point, out var gap) && gap <= reach;
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }
}
