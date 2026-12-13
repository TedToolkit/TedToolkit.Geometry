// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the three-edge rectangular corner in solidcore-ops/src/blend/exact_round.rs.

using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Rounds the three edges incident to one corner of a sharp rectangular solid.</summary>
    /// <param name="body">The input B-rep record, which the operation leaves intact.</param>
    /// <param name="rounds">Exactly three distinct bare line edge IDs at one vertex, each with the same finite radius greater than 1e-12.</param>
    /// <param name="rounded">The result with explicit radial uses on success, or <see langword="null"/> on refusal.</param>
    /// <param name="madeFaces">The three cylindrical faces in selection order followed by their spherical corner patch,
    /// or an empty array on refusal.</param>
    /// <param name="tolerance">The finite positive model-space tolerance for support recognition and trimming.</param>
    /// <returns>True when all three rounds and the spherical corner fit and can be matched to the selection.</returns>
    /// <remarks>The radius must exceed <paramref name="tolerance"/>, and each incident edge must have a remaining span
    /// greater than that tolerance.</remarks>
    /// <exception cref="ArgumentNullException"><paramref name="body"/> is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A selected edge ID, radius, or the tolerance is outside its admitted range.</exception>
    /// <exception cref="ArgumentException">The record fails geometry or topology validation.</exception>
    /// <exception cref="NotSupportedException">A record curve has an unsupported representation.</exception>
    public static bool TryRoundBoxCorner(BrepRecord body, ReadOnlySpan<BrepEdgeRound> rounds,
        [NotNullWhen(true)] out BrepRecord? rounded, out ImmutableArray<BrepFaceId> madeFaces, double tolerance = 1e-8)
    {
        ArgumentNullException.ThrowIfNull(body);
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));

        body.ValidateTopology(requireMatchingTrimParameters: true);
        var source = BrepConverter.ToKernel(body);
        rounded = null;
        madeFaces = [];
        if (!TryBuildBoxCornerRound(body, source, rounds, tolerance, out var result, out var corners))
            return false;

        var record = BrepConverter.ToRecordWithRadialUses(result);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        rounded = record;
        madeFaces = corners;
        return true;
    }

    private static bool TryBuildBoxCornerRound(BrepRecord body, Brep source, ReadOnlySpan<BrepEdgeRound> rounds,
        double tolerance, [NotNullWhen(true)] out Brep? rounded, out ImmutableArray<BrepFaceId> madeFaces)
    {
        rounded = null;
        madeFaces = [];
        if (rounds.Length != 3)
            return false;

        Span<BoxRoundEdge> edges = stackalloc BoxRoundEdge[3];
        if (!TryReadBoxRoundEdges(body, source, rounds, edges))
            return false;
        var radius = rounds[0].Radius;
        if (rounds[1].Radius != radius || rounds[2].Radius != radius)
            return false;

        var corner = edges[0].Start;
        if (!edges[1].HasEndpoint(corner) || !edges[2].HasEndpoint(corner))
            corner = edges[0].End;
        if (!edges[1].HasEndpoint(corner) || !edges[2].HasEndpoint(corner) ||
            !ExactRoundBuilder.TryRoundEdges(source, rounds, out var result, tolerance))
            return false;

        Span<int> faceForSelection = stackalloc int[3];
        if (!TryMatchBoxRoundCylinders(result, rounds, edges, faceForSelection, tolerance))
            return false;

        var inward = default(Vector3d);
        foreach (var edge in edges)
            inward = inward.Add(edge.Start == corner ? edge.Direction : edge.Direction.Scale(-1));
        var center = source.GetVertex(corner).Point.Along(inward, radius);
        var patch = -1;
        for (var i = 0; i < result.Faces.Length; i++)
        {
            if (result.Faces[i].SurfaceLabel is not BallPatchLabel ball)
                continue;
            if (patch >= 0 || ball.Radius != radius || !(ball.Center.OffsetFrom(center).Length <= tolerance))
                return false;
            patch = i;
        }
        if (patch < 0)
            return false;

        rounded = result;
        madeFaces = [new(faceForSelection[0]), new(faceForSelection[1]), new(faceForSelection[2]), new(patch)];
        return true;
    }
}
