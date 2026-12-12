// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the exact Plane/Cone leg of the cusp continuation in
// blend/fillet_exact.rs, blend/fillet_corner/topology/join.rs and
// blend/fillet_solver/p2.rs::rail_edgeuse_intersect.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    internal sealed record NativeCuspRegularRound(CircularRoundPatch Patch, BrepFaceId Roof, BrepFaceId Boss,
        BrepFaceId Cliff, BrepEdgeId RoofRim, BrepEdgeId BossRuling, BrepEdgeId JoinRim,
        Point3d CliffRoof, Point3d CliffBoss, Point3d JoinRoof, Point3d JoinBoss);

    // The exact circular leg is held by the planar End and the G1 Join. The
    // Join section belongs to both legs and supplies the other leg's through
    // point. Read the crossing on each existing roof edge before fitting the
    // closed contours, and continue the tangent boss ruling at the End.
    internal static bool TryConstructNativeCuspRegularRound(Brep lead, Brep.MixedCuspRolloverPlan plan,
        double radius, double tolerance, CancellationToken cancellationToken,
        [NotNullWhen(true)] out NativeCuspRegularRound? exact)
    {
        exact = null;
        cancellationToken.ThrowIfCancellationRequested();
        var remnant = lead.GetEdge(plan.Remnant);
        if (plan.CliffEnds is not [var cliffVertex] ||
            remnant.StartVertex != cliffVertex && remnant.EndVertex != cliffVertex ||
            !(radius > tolerance) ||
            !TryReadOpenCircle(remnant, tolerance / 8, out var guide, out var guideSweep) ||
            !TryReadSector(lead, plan.Remnant, out var sector) ||
            !TryReadLeaving(remnant, cliffVertex, out var sweepDirection) ||
            !sector.TryGetNormals(lead, cliffVertex, sweepDirection, out var firstNormal, out var secondNormal))
            return false;

        var (roof, boss, inward, wallInward) = lead.GetFace(sector.First.Face).SurfaceLabel is CylinderFaceLabel
            ? (sector.Second.Face, sector.First.Face, secondNormal, firstNormal)
            : (sector.First.Face, sector.Second.Face, firstNormal, secondNormal);
        if (boss != plan.EndFace ||
            lead.GetFace(boss).SurfaceLabel is not CylinderFaceLabel cylinder ||
            lead.GetFace(roof).Plane is null ||
            !TryReadOpenCap(lead, roof, boss, plan.Remnant, cliffVertex, out var cliff) ||
            lead.GetFace(cliff.Id).Plane is null ||
            !TryReadJoinRim(lead, plan, roof, tolerance, out var joinRim, out _, out _))
            return false;

        var axis = cylinder.Frame.ZAxis;
        var far = lead.GetVertex(cliffVertex).Point;
        var atRoof = cylinder.Frame.Origin.Along(axis, far.OffsetFrom(cylinder.Frame.Origin).Dot(axis));
        if (Math.Abs(cylinder.Radius - guide.Radius) > tolerance / 8 ||
            atRoof.OffsetFrom(guide.Center).Length > tolerance / 8 ||
            !far.OffsetFrom(atRoof).TryNormalizeDirection(out var farRay) ||
            inward.Cross(axis).Length > AngularRoundoff ||
            wallInward.Dot(farRay) >= 0 ||
            !FollowsCuspEndSegment(lead.GetEdge(cliff.First), cliffVertex, far, cliff.FirstEnd, tolerance) ||
            !FollowsCuspEndSegment(lead.GetEdge(cliff.Second), cliffVertex, far, cliff.SecondEnd, tolerance) ||
            !cliff.SecondEnd.OffsetFrom(far).TryNormalizeDirection(out var downhill) ||
            downhill.Cross(axis).Length > AngularRoundoff ||
            downhill.Dot(inward) <= 0)
            return false;

        var major = cylinder.Radius + radius;
        if (!TrySolveNativeCuspRegularContacts(lead, plan, roof, boss, cliff.First, cliff.Second, joinRim,
                radius, tolerance, cancellationToken, out var contacts) ||
            !contacts.JoinRoof.OffsetFrom(atRoof).TryNormalizeDirection(out var joinRay))
            return false;
        var sweepSense = Math.Sign(axis.Cross(farRay).Dot(sweepDirection));
        if (sweepSense == 0)
            return false;
        var signedAngle = Math.Atan2(axis.Dot(farRay.Cross(joinRay)), farRay.Dot(joinRay));
        var angle = sweepSense * signedAngle;
        if (angle <= 0)
            angle += Math.Tau;
        if (!(angle > 0 && angle < guideSweep + tolerance / major))
            return false;

        var outward = inward.Scale(-1);
        var plane = new PlanarSurface3d(far, farRay, outward.Cross(farRay));
        var wall = new CylinderSurface3d(cylinder.Frame, cylinder.Radius);
        if (!TryCreateCircularRound(new(plane, radius), new(wall, radius), far, sweepSense * angle, out var patch, tolerance))
            return false;
        if (patch.FirstRail.Circle.Evaluate(patch.FirstRail.EndAngleRadians).OffsetFrom(contacts.JoinRoof).Length > tolerance ||
            patch.SecondRail.Circle.Evaluate(patch.SecondRail.EndAngleRadians).OffsetFrom(contacts.JoinBoss).Length > tolerance ||
            patch.SecondRail.Circle.Evaluate(0).OffsetFrom(contacts.CliffBoss).Length > tolerance)
            return false;

        exact = new(patch, roof, boss, cliff.Id, cliff.First, cliff.Second, joinRim,
            contacts.CliffRoof, contacts.CliffBoss, contacts.JoinRoof, contacts.JoinBoss);
        return true;
    }

    private static bool TryReadJoinRim(Brep lead, Brep.MixedCuspRolloverPlan plan, BrepFaceId roof, double tolerance,
        out BrepEdgeId joinRim, out Point3d joint, out Point3d other)
    {
        joinRim = default;
        joint = lead.GetVertex(plan.Joint).Point;
        other = default;
        var found = false;
        foreach (var id in lead.GetFaceEdgeIds(roof))
        {
            if (id == plan.Remnant)
                continue;
            var edge = lead.GetEdge(id);
            var otherVertex = edge.StartVertex == plan.Joint ? edge.EndVertex :
                edge.EndVertex == plan.Joint ? edge.StartVertex : null;
            if (otherVertex is not { } next)
                continue;
            if (found || lead.GetRadialEdgeUses(id) is not [var a, var b] ||
                a.Face != plan.ConvexRoundFace && b.Face != plan.ConvexRoundFace)
                return false;
            other = lead.GetVertex(next).Point;
            if (!FollowsCuspEndSegment(edge, plan.Joint, joint, other, tolerance))
                return false;
            joinRim = id;
            found = true;
        }
        return found;
    }

    private static bool FollowsCuspEndSegment(BrepEdge edge, BrepVertexId corner, Point3d from, Point3d to, double tolerance) =>
        edge.StartVertex == corner ? FollowsBoxSegment(edge, from, to, tolerance) :
        edge.EndVertex == corner && FollowsBoxSegment(edge, to, from, tolerance);

}
