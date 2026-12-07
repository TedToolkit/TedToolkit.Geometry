// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the straight rolling-ball and three-edge mixed-corner stages of SolidCore.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private static bool TryInsertPlanarMixedRound(Brep body, BrepEdgeRound first, BrepEdgeRound second,
        [NotNullWhen(true)] out Brep? solid, double tolerance)
    {
        solid = null;
        try
        {
            if (!TryGetMixedCornerSideRoles(body, first.Edge, second.Edge, out var roles) ||
                !TryReadMixedCornerFaces(body, roles, out var crossingWall, out var extendingWall) ||
                !TryReadSector(body, roles.CrossingRound, out var a) || !TryReadSector(body, roles.ExtendingRound, out var b) ||
                !TryCommonFace(a, b, out var common) ||
                !TryChartOpenBlendPlanes(body, [common, crossingWall, extendingWall], tolerance, out var host))
                return false;
            var crossingRadius = roles.CrossingRound == first.Edge ? first.Radius : second.Radius;
            var extendingRadius = roles.ExtendingRound == first.Edge ? first.Radius : second.Radius;
            return TryConstructRound(host, roles.CrossingRound, roles.Vertex, common, crossingWall, crossingRadius,
                    tolerance, out var crossing) &&
                TryConstructRound(host, roles.ExtendingRound, roles.Vertex, common, extendingWall, extendingRadius,
                    tolerance, out var extending) &&
                TryCreateMixedCornerOpenShell(host, roles, crossing, extending, out var open, tolerance) &&
                TryClosePreparedMixedCorner(open.Body, open.Corner, open.OriginalSide, out solid, tolerance);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return false;
        }
    }

    private static bool TryConstructRound(Brep body, BrepEdgeId guide, BrepVertexId corner, BrepFaceId common, BrepFaceId wall,
        double radius, double tolerance, [NotNullWhen(true)] out MixedCornerRoundSupport? support)
    {
        support = null;
        var edge = body.GetEdge(guide);
        var endpoint = edge.StartVertex == corner ? edge.EndVertex : edge.StartVertex;
        if (!IsOpen(edge) || endpoint is not { } far || !TryReadOpenCap(body, common, wall, guide, far, out var cap) ||
            !body.TryReadRadialFaceSides(common, wall, out var use1, out var use2, requireMaterial: true) ||
            !TryReadPlanarRoundFace(body, use1, tolerance, out var first) ||
            !TryReadPlanarRoundFace(body, use2, tolerance, out var second))
            return false;
        var origin = body.GetVertex(corner).Point;
        var last = body.GetVertex(far).Point;
        if (!FollowsBoxSegment(edge, body.GetVertex(edge.StartVertex!.Value).Point, body.GetVertex(edge.EndVertex!.Value).Point, tolerance) ||
            !last.OffsetFrom(origin).TryNormalizeDirection(out var axis))
            return false;

        var side = ReadOpenRoundSide(first, second, cap.FirstEnd, cap.SecondEnd, last);
        var reach = 4 * radius;
        if (side == 0 || !double.IsFinite(reach) ||
            !TryCreateStraightRound(PlaneForOpenRound(first, side, radius), PlaneForOpenRound(second, side, radius),
                origin.Along(axis, -reach), last.Along(axis, reach), out var round, tolerance))
            return false;
        support = new(round.Surface, SurfaceBoundarySides.MinimumV, radius, axis);
        return true;
    }
}
