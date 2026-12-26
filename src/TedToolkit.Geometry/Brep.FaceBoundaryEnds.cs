// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/measure.rs::Body::face_boundary_ends.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Gets the two extreme points of the exact trim curves of selected faces along a direction.</summary>
    /// <param name="faces">The selected face IDs. All of their boundary loops contribute, with each edge counted once.</param>
    /// <param name="axis">A finite nonzero direction. Its magnitude does not affect the result.</param>
    /// <param name="cancellationToken">Cancels boundary traversal and curve extrema isolation.</param>
    /// <returns>The points of least and greatest projection, or null when there are no boundary edges.</returns>
    /// <exception cref="ArgumentException">The direction is zero or nonfinite.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A face ID is outside this snapshot.</exception>
    /// <exception cref="InvalidOperationException">A selected face has no boundary loops.</exception>
    /// <exception cref="NotSupportedException">A boundary has no exact curve supported by this query.</exception>
    /// <exception cref="ArithmeticException">A curve evaluation or extrema isolation could not be certified.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public (Point3d Minimum, Point3d Maximum)? GetFaceBoundaryEnds(ReadOnlySpan<BrepFaceId> faces, Vector3d axis,
        CancellationToken cancellationToken = default)
    {
        var direction = CurveDirectionalEnds.Normalize(axis);
        var edges = new SortedSet<int>();
        foreach (var id in faces)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if ((uint)id.Index >= (uint)Faces.Length)
                throw new ArgumentOutOfRangeException(nameof(faces));
            if (GetFace(id).Loops.IsEmpty)
                throw new InvalidOperationException("A selected face has no boundary loops.");
            foreach (var edge in GetFaceEdgeIds(id))
                edges.Add(edge.Index);
        }

        cancellationToken.ThrowIfCancellationRequested();
        (Point3d Minimum, Point3d Maximum)? result = null;
        foreach (var id in edges)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var edge = GetEdge(new(id));
            if (edge.Curve is not { } curve)
                throw new NotSupportedException("A face trim has no spatial curve.");
            var (lo, hi) = CurveDirectionalEnds.Get(curve, edge.Interval, direction, cancellationToken);
            var (minimum, maximum) = result ?? (lo, hi);
            if (direction.Dot(lo.OffsetFrom(minimum)) < 0)
                minimum = lo;
            if (direction.Dot(hi.OffsetFrom(maximum)) > 0)
                maximum = hi;
            result = (minimum, maximum);
        }
        return result;
    }
}
