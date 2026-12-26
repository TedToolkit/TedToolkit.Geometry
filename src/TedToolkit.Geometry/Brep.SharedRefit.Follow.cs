// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/surface_cvs/edit.rs::hold, follows and unproved.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    // Hold the original side in its requested space before negotiating the
    // shared charts. Its exact occupied slots are installed in the shared fit.
    private static bool CanHoldRefitSide(SplinePatchRefitPlan plan, SurfaceBoundarySides side)
    {
        var (u, v) = plan.Source.PlanHeldRefit(plan.DegreeU, plan.DegreeV, plan.SpansU, plan.SpansV, SurfaceBoundarySides.None);
        var alongU = side is SurfaceBoundarySides.MinimumV or SurfaceBoundarySides.MaximumV;
        return plan.Source.GetHeldBoundary(side, alongU ? plan.DegreeU : plan.DegreeV, alongU ? u : v) is not null;
    }

    private void InstallRefitFollower(BrepEdgeId edge, BrepEdgeUseReference use, BrepEdge candidate,
        BrepLoop[] loops, CancellationToken token)
    {
        var neighbor = GetFace(use.Face);
        var plane = ReadBooleanTrimPlane(neighbor);
        if (plane is null || SurfaceParameterCurves.OnPlane(plane, candidate.Curve, candidate.Interval) is not BSplineCurve2d trim)
            throw CannotFollowRefitSide(edge, use.Face);

        // The projection is affine in the intrinsic edge clock. The control
        // hull keeps every station inside the retained support rectangle.
        var domain = neighbor.Surface.ActiveSurfaceBounds;
        foreach (var point in trim.ControlPoints)
            if (!domain.Contains(point))
                throw CannotFollowRefitSide(edge, use.Face);
        if (!candidate.Curve.TryBoundLiftGap(trim, neighbor.Surface, out var gap, candidate.Interval,
                resolution: Tolerance, sufficientBound: Tolerance, cancellationToken: token) || gap > Tolerance)
            throw CannotFollowRefitSide(edge, use.Face);

        // Trim reversal belongs to the loop walk. The edge and UV curve both
        // keep the spatial edge's intrinsic parameter and direction.
        var loop = neighbor.Loops[use.LoopIndex];
        var previous = loops[loop.Index];
        var trims = new BrepTrim[previous.TrimCount];
        for (var i = 0; i < trims.Length; i++)
            trims[i] = previous.GetTrim(i);
        trims[use.TrimIndex] = trims[use.TrimIndex] with { ParameterCurve = trim };
        loops[loop.Index] = new(trims);
    }

    private static NotSupportedException CannotFollowRefitSide(BrepEdgeId edge, BrepFaceId face) =>
        new($"Face {face.Index} cannot follow edge {edge.Index} within body tolerance.");
}
