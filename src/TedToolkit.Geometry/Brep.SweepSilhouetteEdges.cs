// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts blend/hcr.rs::is_silhouette_edge.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Finds existing exterior edges on the outline of a parallel view.</summary>
    /// <param name="direction">The finite, nonzero viewing direction.</param>
    /// <param name="cancellationToken">Cancels classification between edges.</param>
    /// <returns>Silhouette edge IDs in snapshot order.</returns>
    /// <remarks>Free sheet boundaries are included. Wires and faces with only interior sides are excluded.
    /// The method classifies the edges already in this snapshot. Smooth interior silhouettes require face splitting.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The direction is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public BrepEdgeId[] GetSweepSilhouetteEdges(Vector3d direction, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (!direction.IsFinite || !direction.TryNormalizeDirection(out var view))
            throw new ArgumentOutOfRangeException(nameof(direction));

        var (natural, reversed) = ReadExteriorSweepSides();
        var silhouettes = new List<BrepEdgeId>();
        for (var i = 0; i < _edges.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            BrepEdgeId edge = new(i);
            var uses = GetRadialEdgeUses(edge);
            BrepEdgeUseReference? first = null;
            BrepEdgeUseReference? next = null;
            BrepEdgeUseReference? last = null;
            foreach (var use in uses)
            {
                if (!natural[use.Face.Index] && !reversed[use.Face.Index])
                    continue;
                if (first.HasValue)
                    next ??= use;
                else
                    first = use;
                last = use;
            }
            if (first is not { } primary)
                continue;
            var index = primary.Face.Index;
            var side = new BrepFaceUse(primary.Face, reversed[index] && !natural[index]);
            var walksBackward = primary.IsUpper != side.IsReversed;
            // Radial order is intrinsic to the edge and the face side determines the direction of the walk.
            var radial = walksBackward ? next : last;
            if (!next.HasValue || radial is { } partner &&
                IsSweepSilhouette(edge, primary, side, partner, walksBackward, view, natural[index] && reversed[index]))
                silhouettes.Add(edge);
        }
        return [.. silhouettes];
    }

    private (bool[] Natural, bool[] Reversed) ReadExteriorSweepSides()
    {
        var natural = new bool[_faces.Length];
        var reversed = new bool[_faces.Length];
        foreach (var region in _regions)
            if (region.IsExterior)
                foreach (var shell in region.Shells)
                    foreach (var use in GetShell(shell).Faces)
                        (use.IsReversed ? reversed : natural)[use.Face.Index] = true;
        return (natural, reversed);
    }

    private bool IsSweepSilhouette(BrepEdgeId edge, BrepEdgeUseReference primary, BrepFaceUse primarySide,
        BrepEdgeUseReference radial, bool walksBackward, Vector3d view, bool bothSidesExterior)
    {
        var radialSide = new BrepFaceUse(radial.Face, radial.IsUpper == walksBackward);
        var t = GetEdge(edge).Interval.Evaluate(.5123);
        if (!TryGetEdgeUseBinormal(primary, t, primarySide, out var first, projectWhenTrimMissing: true) ||
            !TryGetEdgeUseBinormal(radial, t, radialSide, out var second, projectWhenTrimMissing: true) ||
            first.FaceNormal.Dot(view) * second.FaceNormal.Dot(view) >= 1e-6)
            return false;
        if (bothSidesExterior)
            return true;
        if (!first.Tangent.TryNormalizeDirection(out var tangent))
            return false;
        var projected = tangent.Cross(view).Cross(tangent);
        if (projected.LengthSquared < 1e-24)
            return false;
        var angleLimit = .01 * Math.PI / 180;
        return projected.AngleTo(first.Binormal) < angleLimit || projected.AngleTo(second.Binormal) < angleLimit ||
            !IsDirectionInsideSector(projected, first.Binormal, first.FaceNormal.Scale(-1), second.Binormal);
    }
}
