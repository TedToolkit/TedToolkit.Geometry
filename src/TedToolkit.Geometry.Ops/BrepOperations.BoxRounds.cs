// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the single-edge and all-edge rectangular cases of solidcore-ops/src/blend/exact_round.rs.

using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Rounds one edge of a sharp rectangular solid with a square-ended cylindrical face.</summary>
    /// <param name="body">The input B-rep record, which the operation leaves intact.</param>
    /// <param name="edge">The edge ID in the input record.</param>
    /// <param name="radius">The finite constant radius in model units, greater than 1e-12.</param>
    /// <param name="rounded">The result with explicit radial uses on success, or <see langword="null"/> on refusal.</param>
    /// <param name="roundFace">The new cylindrical face ID in <paramref name="rounded"/> on success, or the default ID on refusal.</param>
    /// <param name="tolerance">The finite positive model-space tolerance for support recognition and trimming.</param>
    /// <returns>True when the selected edge can be rounded and the closed result can be represented.</returns>
    /// <remarks>A body outside the rectangular shape or a radius that leaves insufficient trim clearance returns false.</remarks>
    /// <exception cref="ArgumentNullException"><paramref name="body"/> is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The edge ID, radius, or tolerance is outside its admitted range.</exception>
    /// <exception cref="ArgumentException">The record fails geometry or topology validation.</exception>
    /// <exception cref="NotSupportedException">A record curve has an unsupported representation.</exception>
    public static bool TryRoundBoxEdge(BrepRecord body, BrepEdgeId edge, double radius,
        [NotNullWhen(true)] out BrepRecord? rounded, out BrepFaceId roundFace, double tolerance = 1e-8)
    {
        ArgumentNullException.ThrowIfNull(body);
        body.ValidateTopology(requireMatchingTrimParameters: true);
        var source = BrepConverter.ToKernel(body);
        if ((uint)edge.Index >= (uint)source.Edges.Length)
            throw new ArgumentOutOfRangeException(nameof(edge));

        rounded = null;
        roundFace = default;
        if (!ExactRoundBuilder.TryRoundEdges(source, [edge], radius, out var result, tolerance))
            return false;

        var record = BrepConverter.ToRecordWithRadialUses(result);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        for (var i = 0; i < record.Faces.Length; i++)
        {
            if (record.Faces[i].SurfaceLabel is not CylinderSurfaceRecord)
                continue;

            rounded = record;
            roundFace = new(i);
            return true;
        }
        return false;
    }

    /// <summary>Rounds all twelve edges of a sharp rectangular solid with one constant radius.</summary>
    /// <param name="body">The input B-rep record, which the operation leaves intact.</param>
    /// <param name="radius">The finite radius in model units, greater than 1e-12.</param>
    /// <param name="rounded">The result with explicit radial uses on success, or <see langword="null"/> on refusal.</param>
    /// <param name="madeFaces">The twelve cylindrical face IDs followed by the eight spherical patch IDs.
    /// Each group follows result record order. The array is empty on refusal.</param>
    /// <param name="tolerance">The finite positive model-space tolerance for support recognition and trimming.</param>
    /// <returns>True when the result can be built as a closed solid.</returns>
    /// <remarks>Each dimension of the box must exceed twice the radius by more than <paramref name="tolerance"/>.</remarks>
    /// <exception cref="ArgumentNullException"><paramref name="body"/> is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The radius or tolerance is outside its admitted range.</exception>
    /// <exception cref="ArgumentException">The record fails geometry or topology validation.</exception>
    /// <exception cref="NotSupportedException">A record curve has an unsupported representation.</exception>
    public static bool TryRoundAllBoxEdges(BrepRecord body, double radius,
        [NotNullWhen(true)] out BrepRecord? rounded, out ImmutableArray<BrepFaceId> madeFaces, double tolerance = 1e-8)
    {
        ArgumentNullException.ThrowIfNull(body);
        if (!(radius > 1e-12 && double.IsFinite(radius)))
            throw new ArgumentOutOfRangeException(nameof(radius));
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));

        body.ValidateTopology(requireMatchingTrimParameters: true);
        var source = BrepConverter.ToKernel(body);
        rounded = null;
        madeFaces = [];
        const int edgeCount = 12;
        const int cornerCount = 8;
        if (source.Edges.Length != edgeCount)
            return false;

        Span<BrepEdgeId> edges = stackalloc BrepEdgeId[edgeCount];
        for (var i = 0; i < edges.Length; i++)
            edges[i] = new(i);
        if (!ExactRoundBuilder.TryRoundEdges(source, edges, radius, out var result, tolerance))
            return false;

        var record = BrepConverter.ToRecordWithRadialUses(result);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var faces = ImmutableArray.CreateBuilder<BrepFaceId>(edgeCount + cornerCount);
        var corners = ImmutableArray.CreateBuilder<BrepFaceId>(cornerCount);
        for (var i = 0; i < record.Faces.Length; i++)
        {
            switch (record.Faces[i].SurfaceLabel)
            {
                case CylinderSurfaceRecord:
                    faces.Add(new(i));
                    break;
                case BallPatchSurfaceRecord:
                    corners.Add(new(i));
                    break;
            }
        }
        if (faces.Count != edgeCount || corners.Count != cornerCount)
            return false;

        faces.AddRange(corners);
        rounded = record;
        madeFaces = faces.MoveToImmutable();
        return true;
    }
}
