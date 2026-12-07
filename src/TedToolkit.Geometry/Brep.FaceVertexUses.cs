// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts topology/vertexuse.rs::compute_uv_point and face validity tests 12 and 13.

namespace TedToolkit.Geometry;

/// <summary>The result of projecting a face vertex occurrence into its support chart.</summary>
/// <param name="Vertex">The spatial vertex associated with the occurrence.</param>
/// <param name="Parameters">The UV parameters, including the occurrence's representative across a seam.</param>
/// <param name="Distance">The spatial distance from the vertex to the projected surface point.</param>
public readonly record struct BrepFaceVertexUv(BrepVertexId Vertex, Point2d Parameters, double Distance);

/// <summary>A structural or geometric issue when checking a vertex of a face.</summary>
/// <param name="Vertex">The vertex assigned to the face.</param>
/// <param name="Loop">The loop of the first occurrence, or null when no occurrence was found.</param>
/// <param name="Parameters">The projection parameters, when available.</param>
public readonly record struct BrepFaceVertexIssue(BrepVertexId Vertex, BrepLoopId? Loop, Point2d? Parameters)
{
    /// <summary>Gets whether no directed trim start, singular trim, or point loop represents the vertex.</summary>
    public bool IsMissingOccurrence => !Loop.HasValue;
}

public sealed partial class Brep
{
    /// <summary>Projects a vertex occurrence onto the face chart in the given side's traversal order.</summary>
    /// <param name="faceUse">The face and its orientation.</param>
    /// <param name="loop">The loop of the occurrence.</param>
    /// <param name="index">The traversal index of the trim starting at the vertex, or zero for a point loop.</param>
    /// <param name="sample">The vertex, projected parameters, and distance on success.</param>
    /// <param name="cancellationToken">Cancels trim recovery and the projection search.</param>
    /// <returns>True when a projection could be evaluated.</returns>
    /// <remarks>Adjacent trim endpoints guide the choice of representative at seams and poles. A successful
    /// projection may still have a distance greater than the model tolerance. Missing trims can be recovered for this query.</remarks>
    /// <exception cref="ArgumentException">The loop belongs to another face.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The face or traversal index is invalid.</exception>
    /// <exception cref="OperationCanceledException">The query was canceled.</exception>
    public bool TryEvaluateFaceVertexUseUv(BrepFaceUse faceUse, BrepLoopId loop, int index, out BrepFaceVertexUv sample,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var face = RequireFaceForQuery(faceUse.Face);
        var boundary = GetFaceLoop(faceUse, loop);
        if ((uint)index >= (uint)(boundary.Vertex.HasValue ? 1 : boundary.TrimCount))
            throw new ArgumentOutOfRangeException(nameof(index));
        return TryProjectFaceVertexUse(face, boundary, faceUse.IsReversed, index, out sample, cancellationToken);
    }

    /// <summary>Checks the directed occurrences and trimmed-face classification of a face's vertices.</summary>
    /// <param name="face">The face in this snapshot.</param>
    /// <param name="cancellationToken">Cancels the topology and geometry scans.</param>
    /// <returns>The vertices that lack an occurrence or could not be classified onto the trimmed face.</returns>
    /// <remarks>One occurrence per vertex is checked in the primary side's traversal order. Spatial gap limits are
    /// checked separately by the body tolerance pass.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The face ID is outside the snapshot.</exception>
    /// <exception cref="OperationCanceledException">The check was canceled.</exception>
    public BrepFaceVertexIssue[] CheckFaceVertices(BrepFaceId face, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var entity = RequireFaceForQuery(face);
        var reversed = entity.FirstSideIsReversed;
        var checkedVertices = new HashSet<BrepVertexId>();
        var issues = new List<BrepFaceVertexIssue>();
        foreach (var id in entity.Loops)
        {
            var loop = GetLoop(id);
            var count = loop.Vertex.HasValue ? 1 : loop.TrimCount;
            for (var i = 0; i < count; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (ReadFaceVertexUse(loop, i, reversed) is not { } vertex || !checkedVertices.Add(vertex))
                    continue;
                if (!TryProjectFaceVertexUse(entity, loop, reversed, i, out var sample, cancellationToken))
                    issues.Add(new(vertex, id, null));
                else if (!ClassifiesOnFace(sample))
                    issues.Add(new(vertex, id, sample.Parameters));
            }
        }
        foreach (var vertex in GetFaceBoundary(entity).Vertices)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!checkedVertices.Contains(vertex))
                issues.Add(new(vertex, null, null));
        }
        return issues.ToArray();

        bool ClassifiesOnFace(BrepFaceVertexUv sample)
        {
            var tolerance = Math.Max(Tolerance, FaceQueryTolerance);
            if (sample.Distance <= Math.Max(tolerance, GetVertex(sample.Vertex).Tolerance))
                return true;
            try
            {
                return ClassifyFaceUv(face, sample.Parameters, tolerance).Location != BrepFacePointLocation.Outside;
            }
            catch (Exception error) when (error is ArithmeticException or NotSupportedException)
            {
                return false;
            }
        }
    }

    private BrepVertexId? ReadFaceVertexUse(BrepLoop loop, int index, bool reversed)
    {
        if (loop.Vertex is { } point)
            return point;
        var trim = ReadDirectedLoopTrim(loop, index, reversed);
        if (trim.Edge is not { } id)
            return trim.SingularVertex;
        var edge = GetEdge(id);
        return trim.IsReversed ? edge.EndVertex : edge.StartVertex;
    }

    internal bool HasVertexUse(BrepFaceId face, BrepVertexId vertex)
    {
        foreach (var loopId in GetFace(face).Loops)
        {
            var loop = GetLoop(loopId);
            if (loop.Vertex == vertex)
                return true;
            for (var i = 0; i < loop.TrimCount; i++)
                if (ReadFaceVertexUse(loop, i, reversed: false) == vertex)
                    return true;
        }
        return false;
    }

    private bool TryProjectFaceVertexUse(BrepFace face, BrepLoop loop, bool reversed, int index, out BrepFaceVertexUv sample,
        CancellationToken cancellationToken)
    {
        sample = default;
        if (ReadFaceVertexUse(loop, index, reversed) is not { } id)
            return false;
        var vertex = GetVertex(id);
        var surface = face.Surface;
        var chart = surface.ActiveSurfaceBounds;
        var support = face.NurbsForm;
        var natural = support.ActiveSurfaceBounds;
        var zone = Tolerance + vertex.Tolerance;
        try
        {
            var current = loop.Vertex.HasValue ? null : ReadVertexUseEndpoint(face, ReadDirectedLoopTrim(loop, index, reversed), 0);
            var previous = current.HasValue ? ReadVertexUseEndpoint(face,
                ReadDirectedLoopTrim(loop, (index + loop.TrimCount - 1) % loop.TrimCount, reversed), 1) : null;
            Point2d? hint = current is { } start && previous is { } end ? ChooseVertexUseUvSeed(support, natural, start, end) : current?.Point;
            Point2d? seed = hint is { } uv ? new(Math.Clamp(uv.X, chart.Min.X, chart.Max.X), Math.Clamp(uv.Y, chart.Min.Y, chart.Max.Y)) : null;
            cancellationToken.ThrowIfCancellationRequested();
            SurfacePointDrop drop = default;
            if (face.Plane is { } plane)
            {
                if (!plane.TryDropPoint(vertex.Point, out drop, chart))
                    return false;
            }
            else if (seed is not { } guess || !surface.TryDropPointFromSeed(vertex.Point, chart, guess, out drop) ||
                     drop.Distance > zone || Math.Abs(drop.Parameters.X - guess.X) > natural.Width / 2 ||
                     Math.Abs(drop.Parameters.Y - guess.Y) > natural.Height / 2)
            {
                var intersected = loop.Vertex.HasValue && surface.TryDropPoint(vertex.Point, out drop, chart,
                    SurfacePointDropMode.OnSurface, zone);
                if (!intersected && !surface.TryDropPoint(vertex.Point, out drop, chart,
                        preferredParameters: current?.Point, distanceTolerance: zone))
                    return false;
            }
            cancellationToken.ThrowIfCancellationRequested();
            var parameters = drop.Parameters;
            if (seed is { } anchor)
            {
                parameters = new(WrapVertexUseUv(support, SurfaceParameterAxis.U, natural.Width, anchor.X, parameters.X),
                    WrapVertexUseUv(support, SurfaceParameterAxis.V, natural.Height, anchor.Y, parameters.Y));
            }
            sample = new(id, parameters, drop.Distance);
            return true;
        }
        catch (Exception error) when (error is ArithmeticException or NotSupportedException)
        {
            return false;
        }
    }

    private (Point2d Point, Vector2d Tangent)? ReadVertexUseEndpoint(BrepFace face, BrepTrim trim, double fraction)
    {
        try
        {
            var curve = trim.ParameterCurve ?? TryRecoverLoopParameterCurve(face, trim, Tolerance);
            if (curve is null)
                return null;
            var (point, tangent) = EvaluateParameterTrimWithTangent(trim with { ParameterCurve = curve }, fraction);
            var length = curve.DomainEnd - curve.DomainStart;
            return (point, new(tangent.X * length, tangent.Y * length));
        }
        catch (Exception error) when (error is ArithmeticException or NotSupportedException)
        {
            return null;
        }
    }

    private static Point2d ChooseVertexUseUvSeed(BSplineSurface surface, Bounds2d bounds,
        (Point2d Point, Vector2d Tangent) start, (Point2d Point, Vector2d Tangent) end)
    {
        const double effectiveZeroParameter = 1.2e-8;
        const double seamTolerance = 1000 * effectiveZeroParameter;
        var uGap = Math.Abs(start.Point.X - end.Point.X);
        var vGap = Math.Abs(start.Point.Y - end.Point.Y);
        if (uGap <= bounds.Width / 4 && vGap <= bounds.Height / 4)
            return start.Point;
        var closedU = surface.IsClosed(SurfaceParameterAxis.U);
        var closedV = surface.IsClosed(SurfaceParameterAxis.V);
        var acrossU = closedU && Math.Abs(uGap - bounds.Width) <= seamTolerance;
        var acrossV = closedV && Math.Abs(vGap - bounds.Height) <= seamTolerance;
        if (!acrossU && !acrossV)
            return start.Point;

        var corner = closedU && closedV && (AtBound(start.Point.X, bounds.U) || AtBound(start.Point.Y, bounds.V));
        var outgoing = start.Tangent;
        var incoming = end.Tangent;
        if (corner)
            incoming = new(-incoming.X, -incoming.Y);
        else if (acrossU)
            (outgoing, incoming) = (new(outgoing.X, 0), new(incoming.X, 0));
        else
            (outgoing, incoming) = (new(0, outgoing.Y), new(0, incoming.Y));

        if (outgoing.LengthSquared <= seamTolerance * seamTolerance || incoming.LengthSquared <= seamTolerance * seamTolerance)
            return start.Point;
        if (Enters(start.Point))
            return start.Point;
        if (Enters(end.Point))
            return end.Point;
        if (corner)
            for (var i = 0; i < 4; i++)
            {
                var candidate = new Point2d((i & 1) == 0 ? bounds.Min.X : bounds.Max.X,
                    (i & 2) == 0 ? bounds.Min.Y : bounds.Max.Y);
                if (Enters(candidate))
                    return candidate;
            }
        return start.Point;

        static bool AtBound(double parameter, ParameterInterval range) =>
            Math.Abs(parameter - range.Min) <= seamTolerance || Math.Abs(parameter - range.Max) <= seamTolerance;
        bool Enters(Point2d point) => IsInside(point, outgoing) && IsInside(point, incoming);
        bool IsInside(Point2d point, Vector2d direction) => bounds.Contains(
            new(point.X + .001 * direction.X, point.Y + .001 * direction.Y), effectiveZeroParameter);
    }

    private static double WrapVertexUseUv(BSplineSurface surface, SurfaceParameterAxis axis, double period, double seed, double parameter)
    {
        var difference = parameter - seed;
        if (!(double.IsFinite(period) && Math.Abs(difference) > period / 2) || !surface.IsClosed(axis))
            return parameter;
        var shift = Math.Round(difference / period) * period;
        return Math.Abs(difference - shift) <= .01 * period ? parameter - shift : parameter;
    }
}
