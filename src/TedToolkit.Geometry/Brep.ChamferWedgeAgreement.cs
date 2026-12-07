// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts edges_share_wedge in solidcore-ops/src/blend.rs and its blend edge-use test.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private static readonly double BlendWedgeCreaseDot = Math.Cos(89.5 * Math.PI / 180);

    /// <summary>Determines whether the selected blendable edges have the same angle between their outward normals.</summary>
    /// <param name="edges">The edge IDs to measure in this snapshot.</param>
    /// <returns>True for an empty selection or when every measured midpoint angle is within
    /// one millionth of a radian of the first angle. An edge without an evaluable blend wedge returns false.</returns>
    /// <remarks>Each edge must have two distinct incident faces. The blend test admits a knife cusp
    /// and excludes a smooth continuation. This query leaves the body unchanged.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">An edge ID is outside this snapshot.</exception>
    /// <exception cref="ArithmeticException">A required geometric evaluation exceeds double precision.</exception>
    public bool EdgesShareWedge(ReadOnlySpan<BrepEdgeId> edges)
    {
        foreach (var edge in edges)
            if ((uint)edge.Index >= (uint)Edges.Length)
                throw new ArgumentOutOfRangeException(nameof(edges), "An edge ID is outside this snapshot.");

        double? firstAngle = null;
        foreach (var edge in edges)
        {
            if (!IsBlendWedgeMeasurable(edge) || !TryGetChamferSupports(edge, out var supports))
                return false;

            var angle = supports.OutwardNormalAngleRadians;
            if (firstAngle is { } first && Math.Abs(first - angle) > 1e-6)
                return false;

            firstAngle ??= angle;
        }
        return true;
    }

    private bool IsBlendWedgeMeasurable(BrepEdgeId edge)
    {
        var uses = GetRadialEdgeUses(edge);
        if (uses.Length != 2 || uses[0].Face == uses[1].Face ||
            !TryReadChamferFaceSides(uses[0].Face, uses[1].Face, out var firstSide, out var secondSide) ||
            (uses[0].IsUpper ^ firstSide.IsReversed) == (uses[1].IsUpper ^ secondSide.IsReversed))
            return false;

        // Admission is evaluated before the midpoint measurement, at the native blend edge-use station.
        var parameter = GetEdge(edge).Interval.Evaluate(.34);
        if (!TryGetEdgeUseBinormal(uses[0], parameter, firstSide, out var first) ||
            !TryGetEdgeUseBinormal(uses[1], parameter, secondSide, out var second))
            return false;

        return first.Binormal.Dot(second.Binormal) > 0 ||
            Math.Abs(first.Binormal.Dot(second.FaceNormal)) >= BlendWedgeCreaseDot &&
            Math.Abs(second.Binormal.Dot(first.FaceNormal)) >= BlendWedgeCreaseDot;
    }
}
