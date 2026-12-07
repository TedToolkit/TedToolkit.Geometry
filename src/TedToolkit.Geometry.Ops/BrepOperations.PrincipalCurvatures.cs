// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts principal_curvatures in SolidCore's solidcore-ops/src/continuity.rs.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Reads the principal curvatures at the closest trimmed face to each query point.</summary>
    /// <param name="record">The portable B-rep whose faces are searched.</param>
    /// <param name="points">Up to 1,048,576 query points with finite coordinates between -1e9 and 1e9.</param>
    /// <returns>One result per input point in order, null where the closest witness has no regular principal frame.</returns>
    /// <remarks>
    /// Each face competes with its closest point within its trims, including the boundary.
    /// Exact ties retain the first face in record order. The winning face is evaluated in its primary sense.
    /// </remarks>
    public static BrepFacePrincipalCurvatures?[] GetPrincipalCurvatures(BrepRecord record, ReadOnlySpan<Coordinate3> points)
    {
        const int maximumPoints = 1 << 20;
        const double maximumCoordinate = 1e9;
        ArgumentOutOfRangeException.ThrowIfGreaterThan(points.Length, maximumPoints, nameof(points));
        foreach (var position in points)
        {
            if (!(Math.Abs(position.X) <= maximumCoordinate && Math.Abs(position.Y) <= maximumCoordinate &&
                Math.Abs(position.Z) <= maximumCoordinate))
                throw new ArgumentOutOfRangeException(nameof(points), "The query coordinates must be finite and within model limits.");
        }

        var body = BrepConverter.ToKernel(record);
        var results = new BrepFacePrincipalCurvatures?[points.Length];
        for (var index = 0; index < points.Length; index++)
        {
            var coordinate = points[index];
            var point = new Point3d(coordinate.X, coordinate.Y, coordinate.Z);
            BrepClosestPoint? nearest = null;
            BrepFaceId nearestFace = default;
            for (var i = 0; i < body.Faces.Length; i++)
            {
                var face = new BrepFaceId(i);
                if (body.ClosestPointOnFace(face, point, body.Tolerance) is { } candidate &&
                    (nearest is null || candidate.Distance < nearest.Value.Distance))
                {
                    nearest = candidate;
                    nearestFace = face;
                }
            }
            if (nearest is { } witness)
                results[index] = body.GetFacePrincipalCurvatures(nearestFace, witness.Point);
        }
        return results;
    }
}
