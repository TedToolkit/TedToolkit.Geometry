// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts cross_uses_convex_fillet in SolidCore's blend/fillet_corner/topology/mixed_3x2.rs.

namespace TedToolkit.Geometry;

/// <summary>The original edges that determine the two rails of a three-edge mixed round corner.</summary>
/// <param name="Vertex">The common vertex on the unrounded body.</param>
/// <param name="SideEdge">The unrounded edge at the corner.</param>
/// <param name="CrossingRound">The edge whose round rail crosses the side edge.</param>
/// <param name="ExtendingRound">The edge whose round rail crosses the side edge's continuation.</param>
public readonly record struct MixedCornerSideRoles(BrepVertexId Vertex, BrepEdgeId SideEdge, BrepEdgeId CrossingRound,
    BrepEdgeId ExtendingRound);

public static partial class ExactRoundBuilder
{
    /// <summary>Identifies which round crosses the unrounded side and which crosses its continuation.</summary>
    /// <param name="body">The original body with a manifold three-edge vertex.</param>
    /// <param name="first">The first edge selected for rounding.</param>
    /// <param name="second">The second edge selected for rounding.</param>
    /// <param name="roles">The directed roles on success.</param>
    /// <param name="tangencyToleranceRadians">The allowed angle between side-face normals at the vertex, in [0, π/2].</param>
    /// <param name="cancellationToken">Cancels topology inspection and radial-sector evaluation.</param>
    /// <returns>True for a resolved corner with one convex and one concave selected edge.</returns>
    /// <remarks>A tangent side takes its roles from the face corner adjoining the convex edge. The input edge order
    /// does not change the result.</remarks>
    /// <exception cref="ArgumentNullException">The body is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The angle tolerance is invalid.</exception>
    /// <exception cref="OperationCanceledException">Classification was canceled.</exception>
    public static bool TryGetMixedCornerSideRoles(Brep body, BrepEdgeId first, BrepEdgeId second,
        out MixedCornerSideRoles roles, double tangencyToleranceRadians = BSplineSurface.CoonsCornerResolution,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(body);
        if (!(tangencyToleranceRadians >= 0 && tangencyToleranceRadians <= Math.PI / 2))
            throw new ArgumentOutOfRangeException(nameof(tangencyToleranceRadians));
        cancellationToken.ThrowIfCancellationRequested();
        roles = default;
        if (first == second || (uint)first.Index >= (uint)body.Edges.Length || (uint)second.Index >= (uint)body.Edges.Length)
            return false;
        var a = body.GetEdge(first);
        var b = body.GetEdge(second);
        if (!IsOpen(a) || !IsOpen(b))
            return false;
        var atStart = Touches(b, a.StartVertex!.Value);
        if (atStart == Touches(b, a.EndVertex!.Value))
            return false;
        var vertex = atStart ? a.StartVertex.Value : a.EndVertex.Value;
        BrepEdgeId? sideId = null;
        for (var i = 0; i < body.Edges.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            BrepEdgeId candidate = new(i);
            if (candidate == first || candidate == second || !Touches(body.Edges[i], vertex))
                continue;
            if (sideId.HasValue || !IsOpen(body.Edges[i]))
                return false;
            sideId = candidate;
        }
        if (sideId is not { } unrounded || !TryReadSector(body, first, out var firstSector) ||
            !TryReadSector(body, second, out var secondSector) || !TryReadSector(body, unrounded, out var side) ||
            !TryCommonFace(firstSector, secondSector, out var common) ||
            !side.Contains(firstSector.Other(common)) || !side.Contains(secondSector.Other(common)) ||
            SectorConvex(firstSector) is not { } firstConvex || SectorConvex(secondSector) is not { } secondConvex ||
            firstConvex == secondConvex || SectorConvex(side) is not { } crossConvex)
            return false;

        // The executive orders the sharp-corner solver slots by testing its second solver occurrence.
        var firstCrosses = firstConvex != crossConvex;
        if (!TryReadLeaving(body.GetEdge(unrounded), vertex, out var leaving) ||
            !side.TryGetNormals(body, vertex, leaving, out var n1, out var n2))
            return false;
        if (n1.Dot(n2) > 0 && n1.Cross(n2).Length <= Math.Sin(tangencyToleranceRadians))
        {
            var convex = firstConvex ? firstSector : secondSector;
            var wall = convex.Other(common);
            if (!TryReadCornerBinormal(convex, wall, out var convexBinormal) ||
                !TryReadCornerBinormal(side, wall, out var sideBinormal) ||
                !TryReadLeaving(body.GetEdge(convex.Edge), vertex, out var convexLeaving))
                return false;
            const double concavityLimit = -2 * Math.PI / 180;
            crossConvex = convexBinormal.Dot(leaving) >= concavityLimit || sideBinormal.Dot(convexLeaving) >= concavityLimit;
            firstCrosses = firstConvex == crossConvex;
        }
        roles = new(vertex, unrounded, firstCrosses ? first : second, firstCrosses ? second : first);
        return true;

        bool? SectorConvex(MixedEdgeSector edge) => body.IsRadialSectorConvex(body.GetRadialEdgeUses(edge.Edge)[0],
            edge.First, 5, cancellationToken: cancellationToken);

        bool TryReadCornerBinormal(MixedEdgeSector edge, BrepFaceId face, out Vector3d binormal)
        {
            binormal = default;
            var use = edge.First.Face == face ? edge.First : edge.Second;
            var occurrences = body.GetRadialEdgeUses(edge.Edge);
            var occurrence = occurrences[0].Face == face ? occurrences[0] : occurrences[1];
            var geometry = body.GetEdge(edge.Edge);
            var parameter = geometry.StartVertex == vertex ? geometry.Interval.Min : geometry.Interval.Max;
            if (!body.TryGetEdgeUseBinormal(occurrence, parameter, use, out var frame))
                return false;
            binormal = frame.Binormal;
            return true;
        }
    }
}
