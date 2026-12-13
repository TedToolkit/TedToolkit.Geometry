// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Applies the held-side split and lift checks used by blend/blend_corner/section_mitre.rs.

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    internal readonly record struct ConicalNotchTurnSideEnd(BrepEdgeId Edge, double Parameter, Point3d Point,
        double SpatialGap, double ConeLift, double NotchLift);

    internal static bool TryProveConicalNotchTurnSideEnd(Brep body, BrepFaceId cone, BrepFaceId notch,
        BrepEdgeId side, Point3d point, out ConicalNotchTurnSideEnd result)
    {
        result = default;
        var radial = body.GetRadialEdgeUses(side);
        if (!point.IsFinite || radial is not [var left, var right] ||
            (left.Face, right.Face) != (cone, notch) && (left.Face, right.Face) != (notch, cone) ||
            body.GetFace(cone).SurfaceLabel is not ConeFaceLabel { HalfAngleRadians: not 0 } ||
            body.GetFace(notch).SurfaceLabel is not CylinderFaceLabel)
            return false;
        var edge = body.GetEdge(side);
        var active = edge.Interval;
        var limit = Math.Min(body.Tolerance, edge.Tolerance > 0 ? edge.Tolerance : body.Tolerance) / 2;
        if (!(limit > 0 && double.IsFinite(limit)) ||
            body.ClosestPointOnEdge(side, point) is not { EdgeParameter: { } parameter } ||
            !(active.Min < parameter && parameter < active.Max) ||
            !edge.Curve.TryBoundDistanceToPoint(new(parameter), point, out var spatial) || spatial > limit)
            return false;

        // The closest point supplies a clock. Enclose the two held lifts at that clock independently of its sampled gap.
        var endpoint = new BSplineCurve(1, [point, point], [active.Min, active.Min, active.Max, active.Max]);
        var coneUse = left.Face == cone ? left : right;
        var notchUse = left.Face == notch ? left : right;
        if (!FitsHeldTrim(coneUse, out var coneLift) || !FitsHeldTrim(notchUse, out var notchLift))
            return false;
        result = new(side, parameter, point, spatial, coneLift, notchLift);
        return true;

        bool FitsHeldTrim(BrepEdgeUseReference use, out double lift)
        {
            lift = 0;
            var face = body.GetFace(use.Face);
            var trim = body.GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
            var uv = trim.ParameterCurve;
            if (trim.Edge != side || !active.HasSameBounds(uv.DomainStart, uv.DomainEnd))
                return false;
            while (uv is BoundedUvCurve bounded)
                uv = bounded.Source;
            if (!endpoint.TryBoundLiftGapAt(uv, face.Surface, parameter, out var before, SplineKnotSide.Left) ||
                !endpoint.TryBoundLiftGapAt(uv, face.Surface, parameter, out var after, SplineKnotSide.Right))
                return false;
            lift = Math.Max(before.Max, after.Max);
            return lift <= limit;
        }
    }
}
