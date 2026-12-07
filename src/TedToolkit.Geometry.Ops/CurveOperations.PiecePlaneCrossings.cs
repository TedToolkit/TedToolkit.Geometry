// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts piece_plane_crossings in solidcore-ops/src/curve.rs.

using System.Collections.Immutable;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class CurveOperations
{
    /// <summary>Finds isolated intersections of ordered free curve pieces with an infinite plane.</summary>
    /// <param name="pieces">The curves and their inclusive intervals in each curve's own parameters.</param>
    /// <param name="plane">The plane origin and orthonormal axes of the returned coordinates.</param>
    /// <returns>The isolated hits in piece and curve order, expressed in the supplied plane chart.</returns>
    /// <remarks>
    /// Coplanar intervals contribute no hits. When a hit lies within the inclusive model zone tolerance
    /// of an earlier retained hit in the plane chart, the earlier hit is kept. An empty input returns an
    /// empty result without inspecting the plane.
    /// </remarks>
    /// <inheritdoc cref="FindPlaneCrossings" path="/exception"/>
    /// <exception cref="ArithmeticException">The distance between two section points exceeds the finite range.</exception>
    public static ImmutableArray<Coordinate2> FindPiecePlaneCrossings(
        ReadOnlySpan<(CurveRecord Curve, double Start, double End)> pieces, FrameRecord plane)
    {
        if (pieces.IsEmpty)
            return [];

        var points = ImmutableArray.CreateBuilder<Coordinate2>();
        foreach (var (curve, start, end) in pieces)
        {
            foreach (var hit in FindPlaneCrossings(curve, start, end, plane))
            {
                if (!ContainsEarlierHit(hit))
                    points.Add(hit);
            }
        }
        return points.ToImmutable();

        bool ContainsEarlierHit(Coordinate2 hit)
        {
            foreach (var point in points)
            {
                var distance = double.Hypot(point.X - hit.X, point.Y - hit.Y);
                if (!double.IsFinite(distance))
                    throw new ArithmeticException("The distance between two plane crossing points exceeds the finite range.");
                if (distance <= PlaneSectionTolerance)
                    return true;
            }
            return false;
        }
    }
}
