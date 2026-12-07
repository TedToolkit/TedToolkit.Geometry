// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts point picks in SolidCore's solidcore-ops/src/pick.rs.

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>Why a position could not select a unique B-rep entity.</summary>
public enum BrepPointPickFailure
{
    /// <summary>No entity lies within the requested reach.</summary>
    OutOfReach,
    /// <summary>Two entities are within reach and their distances differ by at most the body tolerance.</summary>
    Ambiguous,
}

/// <summary>The first input position that failed to select a unique entity.</summary>
/// <param name="PointIndex">The zero-based index of the input position.</param>
/// <param name="Reason">The reason the position missed.</param>
public readonly record struct BrepPointPickMiss(int PointIndex, BrepPointPickFailure Reason);

/// <summary>Reports the selected entities in input-point order or the first miss.</summary>
/// <typeparam name="TId">The snapshot entity ID type.</typeparam>
public readonly record struct BrepPointPickResult<TId> where TId : struct
{
    internal BrepPointPickResult(ImmutableArray<TId> picked) => Picked = picked;

    internal BrepPointPickResult(BrepPointPickMiss miss)
    {
        Picked = [];
        Miss = miss;
    }

    /// <summary>Gets the matched entities on success. Several positions can match the same entity.</summary>
    public ImmutableArray<TId> Picked { get; }

    /// <summary>Gets the first miss, or null when every position matched.</summary>
    public BrepPointPickMiss? Miss { get; }
}

public static partial class BrepOperations
{
    /// <summary>Selects the nearest edge within the requested reach of each position.</summary>
    /// <param name="record">The body whose indices identify the selected edges.</param>
    /// <param name="points">Finite positions in model space, in pick order.</param>
    /// <param name="reach">A finite positive model distance below 1,000,000.</param>
    /// <returns>The selected edges or the first miss.</returns>
    public static BrepPointPickResult<BrepEdgeId> PickEdges(BrepRecord record, ReadOnlySpan<Point3d> points, double reach) =>
        BrepConverter.ToKernel(record).PickEdges(points, reach);

    /// <summary>Selects the nearest edge within the requested reach of each position.</summary>
    /// <param name="body">The snapshot supplying geometry and IDs.</param>
    /// <param name="points">Finite positions in model space, in pick order.</param>
    /// <param name="reach">A finite positive model distance below 1,000,000.</param>
    /// <returns>The selected edges or the first miss.</returns>
    /// <remarks>Projection uses the modeled edge interval. An edge without a projection does not participate.</remarks>
    /// <exception cref="ArgumentNullException">The snapshot is null.</exception>
    /// <exception cref="ArgumentException">An input position is nonfinite.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The reach is invalid.</exception>
    /// <exception cref="ArithmeticException">A required evaluation exceeds the available precision.</exception>
    public static BrepPointPickResult<BrepEdgeId> PickEdges(this Brep body, ReadOnlySpan<Point3d> points, double reach)
    {
        ArgumentNullException.ThrowIfNull(body);
        ValidatePointPicks(points, reach);
        return PickNearest(body.Edges.Length, points, reach, body.Tolerance, index => new BrepEdgeId(index),
            (edge, point) => body.ClosestPointOnEdge(edge, point, body.GetEdge(edge).Tolerance)?.Distance);
    }

    /// <summary>Selects the nearest vertex within the requested reach of each position.</summary>
    /// <param name="record">The body whose indices identify the selected vertices.</param>
    /// <param name="points">Finite positions in model space, in pick order.</param>
    /// <param name="reach">A finite positive model distance below 1,000,000.</param>
    /// <returns>The selected vertices or the first miss.</returns>
    public static BrepPointPickResult<BrepVertexId> PickVertices(BrepRecord record, ReadOnlySpan<Point3d> points, double reach) =>
        BrepConverter.ToKernel(record).PickVertices(points, reach);

    /// <summary>Selects the nearest vertex within the requested reach of each position.</summary>
    /// <param name="body">The snapshot supplying geometry and IDs.</param>
    /// <param name="points">Finite positions in model space, in pick order.</param>
    /// <param name="reach">A finite positive model distance below 1,000,000.</param>
    /// <returns>The selected vertices or the first miss.</returns>
    /// <exception cref="ArgumentNullException">The snapshot is null.</exception>
    /// <exception cref="ArgumentException">An input position is nonfinite.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The reach is invalid.</exception>
    /// <exception cref="ArithmeticException">A vertex distance exceeds the available precision.</exception>
    public static BrepPointPickResult<BrepVertexId> PickVertices(this Brep body, ReadOnlySpan<Point3d> points, double reach)
    {
        ArgumentNullException.ThrowIfNull(body);
        ValidatePointPicks(points, reach);
        return PickNearest(body.Vertices.Length, points, reach, body.Tolerance, index => new BrepVertexId(index),
            (vertex, point) => body.TryGetVertexDistance(vertex, point, out var measured) ? measured.Value :
                throw new ArithmeticException("The vertex distance exceeds the available precision."));
    }

    /// <summary>Finds a face classified at the query position.</summary>
    /// <param name="record">The body whose indices identify the face.</param>
    /// <param name="point">The finite position in model space.</param>
    /// <param name="reach">The finite positive contact zone in model units.</param>
    /// <returns>The matched face, or null when classification yields another entity or no contact.</returns>
    public static BrepFaceId? FindFaceAt(BrepRecord record, Point3d point, double reach) =>
        BrepConverter.ToKernel(record).FindFaceAt(point, reach);

    /// <summary>Finds a face classified at the query position.</summary>
    /// <param name="body">The snapshot supplying geometry and IDs.</param>
    /// <param name="point">The finite position in model space.</param>
    /// <param name="reach">The finite positive contact zone in model units.</param>
    /// <returns>The matched face, or null when classification yields another entity or no contact.</returns>
    /// <remarks>Boundary classification tests vertices and edges before trimmed face interiors.</remarks>
    /// <exception cref="ArgumentNullException">The snapshot is null.</exception>
    /// <exception cref="ArgumentException">The position is nonfinite.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The reach is invalid.</exception>
    public static BrepFaceId? FindFaceAt(this Brep body, Point3d point, double reach)
    {
        ArgumentNullException.ThrowIfNull(body);
        if (!IsFinitePickPoint(point))
            throw new ArgumentException("A finite query point is required.", nameof(point));
        if (!(reach > 0 && double.IsFinite(reach)))
            throw new ArgumentOutOfRangeException(nameof(reach));

        try
        {
            var bodyTolerance = Math.Min(body.Tolerance, double.MaxValue - reach);
            return body.ClassifyPoint(point, tolerance: reach, bodyTolerance: bodyTolerance).Boundary?.Face;
        }
        catch (ArithmeticException)
        {
            return null;
        }
    }

    private static void ValidatePointPicks(ReadOnlySpan<Point3d> points, double reach)
    {
        if (!(reach > 0 && reach < 1e6))
            throw new ArgumentOutOfRangeException(nameof(reach));
        foreach (var point in points)
            if (!IsFinitePickPoint(point))
                throw new ArgumentException("The input positions must be finite.", nameof(points));
    }

    private static bool IsFinitePickPoint(Point3d point) =>
        double.IsFinite(point.X) && double.IsFinite(point.Y) && double.IsFinite(point.Z);

    private static BrepPointPickResult<TId> PickNearest<TId>(int count, ReadOnlySpan<Point3d> points, double reach,
        double bodyTolerance, Func<int, TId> makeId, Func<TId, Point3d, double?> distance) where TId : struct
    {
        var picked = ImmutableArray.CreateBuilder<TId>(points.Length);
        for (var i = 0; i < points.Length; i++)
        {
            var best = -1;
            var nearest = double.PositiveInfinity;
            var next = double.PositiveInfinity;
            for (var index = 0; index < count; index++)
            {
                if (distance(makeId(index), points[i]) is not { } measured || !double.IsFinite(measured))
                    continue;
                if (measured < nearest)
                {
                    next = nearest;
                    nearest = measured;
                    best = index;
                }
                else if (measured < next)
                    next = measured;
            }

            if (best < 0 || nearest > reach)
                return new(new BrepPointPickMiss(i, BrepPointPickFailure.OutOfReach));
            if (next <= reach && next - nearest <= bodyTolerance)
                return new(new BrepPointPickMiss(i, BrepPointPickFailure.Ambiguous));
            picked.Add(makeId(best));
        }

        return new(picked.MoveToImmutable());
    }
}
