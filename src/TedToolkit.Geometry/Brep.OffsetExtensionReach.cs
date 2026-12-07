// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts offset/offset_executive/reach.rs::{extension_reach,edge_reach,corner_reach}.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Estimates how far the displaced surface must reach to meet its offset neighbors.</summary>
    /// <param name="faceUse">The face and the side supplying its normal and radial neighbors.</param>
    /// <param name="distance">The finite signed normal offset of the face and its moving neighbors.</param>
    /// <param name="fixedFaces">Neighboring faces that keep their original surfaces.</param>
    /// <param name="tangencyToleranceRadians">The angle in radians between zero and π/2 within which directions are treated as parallel.</param>
    /// <param name="cancellationToken">Cancels the boundary scan.</param>
    /// <returns>The largest sampled distance, or null if no different face meets this face on the requested side.</returns>
    /// <remarks>The estimate includes inward and outward meetings. It samples the tangent planes at nine stations per edge and
    /// accounts for two successive edge uses at each corner. Seams and lamina edges contribute no neighbor displacement.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">A face ID, the distance or the angle is invalid.</exception>
    /// <exception cref="ArithmeticException">A boundary frame or a distance could not be evaluated.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public double? GetOffsetExtensionReach(BrepFaceUse faceUse, double distance, ReadOnlySpan<BrepFaceId> fixedFaces = default,
        double tangencyToleranceRadians = 1e-3, CancellationToken cancellationToken = default)
    {
        var face = RequireFaceForQuery(faceUse.Face);
        if (!double.IsFinite(distance))
            throw new ArgumentOutOfRangeException(nameof(distance));
        if (!(tangencyToleranceRadians >= 0 && tangencyToleranceRadians <= Math.PI / 2))
            throw new ArgumentOutOfRangeException(nameof(tangencyToleranceRadians));
        foreach (var id in fixedFaces)
            if ((uint)id.Index >= _faces.Length)
                throw new ArgumentOutOfRangeException(nameof(fixedFaces));
        cancellationToken.ThrowIfCancellationRequested();

        var sine = Math.Sin(tangencyToleranceRadians);
        var parallel = Math.Max(sine * sine, BinormalEffectiveZero);
        var largest = 0d;
        var met = false;
        for (var loopIndex = 0; loopIndex < face.Loops.Length; loopIndex++)
        {
            var loop = GetLoop(face.Loops[loopIndex]);
            OffsetReachEnd? start = null, previous = null;
            for (var trimIndex = 0; trimIndex < loop.TrimCount; trimIndex++)
            {
                var trim = loop.GetTrim(trimIndex);
                if (trim.Edge is not { } id)
                    continue;
                var occurrence = new BrepEdgeUseReference(faceUse.Face, loopIndex, trimIndex, false);
                var (opposite, otherSide, _, _) = ReadRadialSector(occurrence, faceUse);
                var edge = GetEdge(id);
                var hasNeighbor = opposite is { } neighbor && neighbor.Face != faceUse.Face;
                var otherDistance = fixedFaces.Contains(otherSide.Face) ? 0 : distance;
                met |= hasNeighbor;
                OffsetReachEnd low = default, high = default;
                for (var station = 0; station <= 8; station++)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    var parameter = edge.Interval.Evaluate(station / 8d);
                    var own = ReadReachFrame(occurrence, faceUse, parameter);
                    var outward = own.Binormal.Scale(-1);
                    var length = hasNeighbor
                        ? ReadSignedReach(own.FaceNormal, ReadReachFrame(opposite!.Value, otherSide, parameter).FaceNormal,
                            outward, distance, otherDistance, parallel)
                        : 0d;
                    largest = Math.Max(largest, Math.Abs(length));
                    var end = new OffsetReachEnd(outward, length);
                    if (station == 0)
                        low = end;
                    high = end;
                }
                // The stored loop visits the same vertices in the reverse order on the other side.
                // The corner solve is symmetric, so pair endpoints in the natural loop order.
                var (first, last) = trim.IsReversed ? (high, low) : (low, high);
                if (previous is { } into)
                    largest = Math.Max(largest, ReadCornerReach(into, first, parallel));
                start ??= first;
                previous = last;
            }
            if (start is { } head && previous is { } tail)
                largest = Math.Max(largest, ReadCornerReach(tail, head, parallel));
        }
        if (!double.IsFinite(largest))
            throw new ArithmeticException("The offset reach exceeds the finite model range.");
        return met ? largest : null;
    }

    private BrepEdgeUseBinormal ReadReachFrame(BrepEdgeUseReference occurrence, BrepFaceUse side, double parameter) =>
        TryGetEdgeUseBinormal(occurrence, parameter, side, out var frame, projectWhenTrimMissing: true) ? frame :
        throw new ArithmeticException("An offset edge has no regular boundary frame.");

    private static double ReadSignedReach(Vector3d own, Vector3d other, Vector3d outward, double distance,
        double otherDistance, double parallel)
    {
        var cosine = own.Dot(other);
        if (distance == otherDistance)
        {
            var denominator = 1 + cosine;
            return denominator <= .5 * parallel ? 0 : distance * other.Dot(outward) / denominator;
        }
        var determinant = 1 - cosine * cosine;
        return determinant <= parallel ? 0 : (otherDistance - cosine * distance) * other.Dot(outward) / determinant;
    }

    private static double ReadCornerReach(OffsetReachEnd into, OffsetReachEnd next, double parallel)
    {
        var dot = into.Outward.Dot(next.Outward);
        var determinant = 1 - dot * dot;
        if (determinant <= parallel)
            return Math.Max(Math.Abs(into.Distance), Math.Abs(next.Distance));
        var a = (into.Distance - dot * next.Distance) / determinant;
        var b = (next.Distance - dot * into.Distance) / determinant;
        return into.Outward.Scale(a).Add(next.Outward.Scale(b)).Length;
    }

    private readonly record struct OffsetReachEnd(Vector3d Outward, double Distance);
}
