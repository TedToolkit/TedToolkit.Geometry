// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts heal/face_props.rs::find_crossed_pole and heal/heal_data/p3.rs::split_edges_at_poles.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>One attempted subdivision of a boundary edge at a natural surface pole.</summary>
/// <param name="Face">The face whose pole was detected.</param>
/// <param name="Pole">The natural support side and spatial position of the pole.</param>
/// <param name="Edge">The input edge. On success it retains the lower parameter interval.</param>
/// <param name="Parameter">The interior station on the defining spatial curve.</param>
/// <param name="Vertex">The new shared vertex, or null if the subdivision was refused.</param>
/// <param name="AddedEdge">The edge on the higher parameter interval, or null if the subdivision was refused.</param>
public readonly record struct BrepPoleEdgeSplit(BrepFaceId Face, SurfacePole3d Pole, BrepEdgeId Edge, double Parameter,
    BrepVertexId? Vertex = null, BrepEdgeId? AddedEdge = null);

/// <summary>The resulting body and the ordered attempts to split edges at poles.</summary>
/// <param name="Body">The snapshot containing the successful subdivisions.</param>
/// <param name="Attempts">The splits and refusals in processing order.</param>
public sealed record BrepPoleEdgeSplitResult(Brep Body, ImmutableArray<BrepPoleEdgeSplit> Attempts);

public sealed partial class Brep
{
    private const double HealingEdgeSplitParameterTolerance = 1.2e-8;

    /// <summary>Splits boundary edges that pass through a natural support pole.</summary>
    /// <param name="cancellationToken">Cancels pole detection, trim subdivision, or verification.</param>
    /// <returns>The edited body and the attempted splits.</returns>
    /// <remarks>After each split the face is rechecked on the current snapshot. The split updates all
    /// incident trims, and both child edges meet at the same vertex. Existing pole vertices are retained.</remarks>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public BrepPoleEdgeSplitResult RepairCrossedBoundaryPoles(CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var body = this;
        var attempts = ImmutableArray.CreateBuilder<BrepPoleEdgeSplit>();
        for (var index = 0; index < _faces.Length; index++)
        {
            var face = new BrepFaceId(index);
            var refused = new Dictionary<(SurfaceBoundarySides Side, BrepEdgeId Edge), double>();
            while (body.FindCrossedBoundaryPole(face, refused, cancellationToken) is { } attempt)
            {
                if (body.TrySplitBoundaryAtPole(attempt, out var result, out var vertex, out var edge, cancellationToken))
                {
                    body = result;
                    attempts.Add(attempt with { Vertex = vertex, AddedEdge = edge });
                }
                else
                {
                    refused[(attempt.Pole.Side, attempt.Edge)] = attempt.Parameter;
                    attempts.Add(attempt);
                }
            }
        }
        return new(body, attempts.ToImmutable());
    }

    private BrepPoleEdgeSplit? FindCrossedBoundaryPole(BrepFaceId id,
        Dictionary<(SurfaceBoundarySides Side, BrepEdgeId Edge), double> refused, CancellationToken token)
    {
        token.ThrowIfCancellationRequested();
        var face = GetFace(id);
        if (face.Plane is not null || face.Loops.IsEmpty)
            return null;
        var faceZone = GetFaceGapTolerance(face);
        var (exact, _, poles) = face.NurbsForm.GetSingularities(faceZone / 2);
        if (exact == SurfaceBoundarySides.None)
            return null;
        var (vertices, edges) = GetFaceBoundary(face);
        foreach (var pole in poles)
        {
            token.ThrowIfCancellationRequested();
            if ((exact & pole.Side) == 0 || vertices.Any(vertex => GetVertex(vertex).Point.OffsetFrom(pole.Position).Length < faceZone))
                continue;
            foreach (var edgeId in edges)
            {
                token.ThrowIfCancellationRequested();
                var edge = GetEdge(edgeId);
                if (edge.StartVertex is not { } start || edge.EndVertex is not { } end || edge.Interval.Length == 0 ||
                    AlreadyMarksPole(start) || AlreadyMarksPole(end))
                    continue;
                var zone = edge.Tolerance + faceZone;
                var hits = BrepCurveGeometry.SolvePoint(edge, pole.Position, new(CurvePointQuery.Intersect, zone, SingleResult: true));
                if (hits is not [var hit, ..] || hit.Distance > zone ||
                    !(edge.Interval.Min < hit.Parameters.Min && hit.Parameters.Min < edge.Interval.Max))
                    continue;
                if (!refused.TryGetValue((pole.Side, edgeId), out var previous) ||
                    Math.Abs(previous - hit.Parameters.Min) >= HealingEdgeSplitParameterTolerance)
                    return new(id, pole, edgeId, hit.Parameters.Min);
            }

            bool AlreadyMarksPole(BrepVertexId vertexId)
            {
                var vertex = GetVertex(vertexId);
                return vertex.Point.OffsetFrom(pole.Position).Length <= vertex.Tolerance + faceZone;
            }
        }
        return null;
    }

    private bool TrySplitBoundaryAtPole(BrepPoleEdgeSplit attempt, out Brep body, out BrepVertexId vertex,
        out BrepEdgeId added, CancellationToken token)
    {
        body = this;
        vertex = default;
        added = default;
        var edge = GetEdge(attempt.Edge);
        var parameter = attempt.Parameter;
        try
        {
            var parameterSlack = HealingEdgeSplitParameterTolerance * (1 + Math.Abs(parameter));
            if (parameter - edge.Interval.Min < parameterSlack || edge.Interval.Max - parameter < parameterSlack ||
                TooCloseToVertex(edge.StartVertex!.Value, new(edge.Interval.Min, parameter)) ||
                TooCloseToVertex(edge.EndVertex!.Value, new(parameter, edge.Interval.Max)))
                return false;

            var newVertex = new BrepVertexId(_vertices.Length);
            var point = edge.Curve.Evaluate(parameter);
            var (split, pieces) = ApplyBoundarySplits([.. _vertices, new(point)], new() { [attempt.Edge] = [(parameter, newVertex)] },
                token, trimContactTolerance: Math.Max(Tolerance, GetFaceGapTolerance(GetFace(attempt.Face)) + edge.Tolerance));
            var children = pieces[attempt.Edge];
            if (!split.TryMeasureBoundarySplitJunctions(_vertices.Length, children, out body, token))
            {
                body = this;
                return false;
            }
            vertex = newVertex;
            added = children[1];
            return true;
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or InvalidOperationException or NotSupportedException)
        {
            body = this;
            return false;
        }

        bool TooCloseToVertex(BrepVertexId id, ParameterInterval interval)
        {
            var zone = GetVertex(id).Tolerance;
            return zone > 0 && edge.Curve.ApproximateLength(2, interval) < zone && edge.Curve.ApproximateLength(10, interval) < zone;
        }
    }
}
