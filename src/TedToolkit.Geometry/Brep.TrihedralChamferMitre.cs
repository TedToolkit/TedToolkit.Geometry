// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's mitred convex planar chamfer corner.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal bool TryInsertNamedTrihedralChamferMitre(ReadOnlySpan<BrepChamferRequest> requests,
        [NotNullWhen(true)] out Brep? chamfered, out IReadOnlyList<BrepFaceId> chamferFaces, double tolerance,
        CancellationToken cancellationToken)
    {
        chamfered = null;
        chamferFaces = [];
        if (requests.Length != 3 || !CanRebuildPlanarChamferCorner() ||
            !TryPrepareChamfers(requests, out var prepared, cancellationToken) || prepared.Length != requests.Length)
            return false;

        Span<BrepEdgeId> selected = stackalloc BrepEdgeId[3];
        var maximum = 0d;
        for (var i = 0; i < selected.Length; i++)
        {
            var item = prepared[i];
            if (item.Definition is not SetbackChamfer { FirstDistance: var first, SecondDistance: var second } ||
                !(first > tolerance && second > tolerance) || item.Edge != requests[i].Edge)
                return false;
            selected[i] = item.Edge;
            maximum = Math.Max(maximum, Math.Max(first, second));
        }
        return TryInsertTrihedralChamferMitre(selected, maximum, out chamfered, out chamferFaces, tolerance,
            cancellationToken, prepared.AsSpan());
    }

    internal bool TryInsertTrihedralChamferMitre(ReadOnlySpan<BrepEdgeId> selected, double setback,
        [NotNullWhen(true)] out Brep? chamfered, out IReadOnlyList<BrepFaceId> chamferFaces, double tolerance,
        CancellationToken cancellationToken, ReadOnlySpan<BrepChamferPreparation> named = default)
    {
        chamfered = null;
        chamferFaces = [];
        cancellationToken.ThrowIfCancellationRequested();
        if (selected.Length != 3 || !(setback > tolerance) || !CanRebuildPlanarChamferCorner() ||
            Array.Exists(_edges, static edge => edge is not { Curve: LineSegment3d, IsNativeBareLine: null } ||
                edge.Interval != new ParameterInterval(0, 1)) ||
            (named.IsEmpty && Array.Exists(_edges, static edge => edge.RayTraversalIsReversed)))
            return false;
        var first = GetEdge(selected[0]);
        if (first.StartVertex is not { } start || first.EndVertex is not { } end)
            return false;
        var junction = IsTrihedralChamferEndpoint(selected, start) ? start : end;
        if (!IsTrihedralChamferEndpoint(selected, junction))
            return false;

        try
        {
            Span<BrepEdgeChamfer> requests = [new(selected[0], setback), new(selected[1], setback), new(selected[2], setback)];
            if (!CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid ||
                !TryReadPlanarChamferCorner(junction, requests, setback, tolerance, cancellationToken, out var corner, named) ||
                corner.Mitre is not { } intersection ||
                Math.Abs(corner.Fan[0].Direction.Dot(corner.Fan[1].Direction)) > CrossingEndAngularRoundoff ||
                Math.Abs(corner.Fan[1].Direction.Dot(corner.Fan[2].Direction)) > CrossingEndAngularRoundoff ||
                Math.Abs(corner.Fan[2].Direction.Dot(corner.Fan[0].Direction)) > CrossingEndAngularRoundoff ||
                !KeepsUnselectedChamferVertices(junction, corner.Fan, corner.Planes.AsSpan(_faces.Length), corner.Origin,
                    corner.Resolution, cancellationToken))
                return false;

            // The three bevel planes close at the proved mitre. Passing only these cuts
            // and the original supports keeps the bevel junction instead of truncating it.
            if (!TryBuildPlanarChamferCell(corner, corner.Planes, tolerance, cancellationToken, out var candidate))
                return false;

            // Every support survived in its original slot. Edges and vertices are freshly built.
            for (var i = 0; i < _faces.Length; i++)
                candidate._faces[i] = candidate._faces[i].WithTolerance(_faces[i].Tolerance);
            if (!named.IsEmpty)
                PreserveChamferRayDirections(candidate);
            candidate = candidate.WithTolerance(Tolerance);
            if (!HasTrihedralChamferMitre(candidate, _faces.Length, corner, intersection) ||
                !CertifyPlanarChamferCorner(candidate, tolerance, cancellationToken) ||
                !candidate.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid)
                return false;

            var ordered = new BrepFaceId[selected.Length];
            for (var i = 0; i < ordered.Length; i++)
            {
                var edge = GetEdge(selected[i]);
                var far = edge.StartVertex == junction ? edge.EndVertex : edge.StartVertex;
                var slot = Array.FindIndex(corner.Fan, item => item.Far == far);
                if (slot < 0)
                    return false;
                ordered[i] = new(_faces.Length + slot);
            }

            cancellationToken.ThrowIfCancellationRequested();
            chamfered = candidate;
            chamferFaces = Array.AsReadOnly(ordered);
            return true;
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }
    }

    private bool IsTrihedralChamferEndpoint(ReadOnlySpan<BrepEdgeId> selected, BrepVertexId id)
    {
        foreach (var pick in selected)
        {
            var edge = GetEdge(pick);
            if (edge.StartVertex != id && edge.EndVertex != id)
                return false;
        }
        return true;
    }

    private void PreserveChamferRayDirections(Brep candidate)
    {
        var directions = new Dictionary<(int First, int Second), Vector3d>();
        for (var i = 0; i < _edges.Length; i++)
        {
            if (GetRadialEdgeUses(new(i)) is not [var a, var b] || _edges[i].Curve is not LineSegment3d line)
                continue;
            var pair = OrderedPair(a.Face.Index, b.Face.Index);
            var direction = line.End.OffsetFrom(line.Start).Scale(_edges[i].RayTraversalIsReversed ? -1 : 1);
            if (!directions.TryAdd(pair, direction) && !(directions[pair].Dot(direction) > 0))
                directions[pair] = default;
        }

        for (var i = 0; i < candidate._edges.Length; i++)
        {
            if (candidate.GetRadialEdgeUses(new(i)) is not [var a, var b] ||
                candidate._edges[i].Curve is not LineSegment3d line ||
                !directions.TryGetValue(OrderedPair(a.Face.Index, b.Face.Index), out var direction))
                continue;
            candidate._edges[i] = candidate._edges[i] with { RayTraversalIsReversed = direction.Dot(line.End.OffsetFrom(line.Start)) < 0 };
        }

        static (int, int) OrderedPair(int a, int b) => (Math.Min(a, b), Math.Max(a, b));
    }

    private static bool HasTrihedralChamferMitre(Brep candidate, int firstBevel, PlanarChamferCorner corner,
        RoundedVector3d intersection)
    {
        var boundaries = new BrepEdgeId[3][];
        var seams = new BrepEdge[3];
        for (var i = 0; i < boundaries.Length; i++)
            boundaries[i] = candidate.GetFaceEdgeIds(new(firstBevel + i));
        for (var i = 0; i < boundaries.Length; i++)
        {
            var next = (i + 1) % boundaries.Length;
            if (boundaries[i].Intersect(boundaries[next]).ToArray() is not [var seam])
                return false;
            seams[i] = candidate.GetEdge(seam);
        }

        return IsMitreVertex(seams[0].StartVertex) || IsMitreVertex(seams[0].EndVertex);

        bool IsMitreVertex(BrepVertexId? endpoint)
        {
            if (endpoint is not { } id || seams.Any(seam => seam.StartVertex != id && seam.EndVertex != id))
                return false;
            var point = candidate.GetVertex(id).Point.OffsetFrom(corner.Origin);
            return (new RoundedVector3d(point) - intersection).ScaledLength().High <= corner.Gate + corner.Resolution;
        }
    }
}
