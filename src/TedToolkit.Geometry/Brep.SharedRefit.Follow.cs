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
        var id = neighbor.Loops[use.LoopIndex];
        var loop = loops[id.Index];
        var trims = new BrepTrim[loop.TrimCount];
        for (var i = 0; i < trims.Length; i++)
            trims[i] = loop.GetTrim(i);

        var plane = ReadBooleanTrimPlane(neighbor);
        var parameters = plane is null ? RecoverFollowerTrim() : ProjectPlanarTrim(plane);

        // The edge and UV curve share the intrinsic clock even on a reversed use.
        trims[use.TrimIndex] = trims[use.TrimIndex] with { ParameterCurve = parameters };
        loops[id.Index] = new(trims);

        ICurve3d ProjectPlanarTrim(PlanarSurface3d support)
        {
            if (!SurfaceParameterCurves.TryRecoverExact(support, new(candidate.Curve, candidate.Interval), out var projected, Tolerance) ||
                projected is not BSplineCurve2d trim)
                throw CannotFollowRefitSide(edge, use.Face);
            var domain = neighbor.Surface.ActiveSurfaceBounds;
            foreach (var point in trim.ControlPoints)
                if (!domain.Contains(point))
                    throw CannotFollowRefitSide(edge, use.Face);
            return trim;
        }

        ICurve3d RecoverFollowerTrim()
        {
            // edit.rs::follows gives the other uses their authored UV clocks. Rebuild only
            // the moving occurrence and align it with the loop before the whole-edge proof.
            var boundary = new SurfaceParameterEdgeUse[trims.Length];
            for (var j = 0; j < trims.Length; j++)
            {
                token.ThrowIfCancellationRequested();
                var trim = trims[j];
                if (trim.Edge is not { } key)
                    throw CannotFollowRefitSide(edge, use.Face);
                if (j == use.TrimIndex)
                {
                    boundary[j] = new(new(candidate.Curve, candidate.Interval, trim.IsReversed));
                    continue;
                }

                var other = GetEdge(key);
                var authored = trim.ParameterCurve is { } uv ? FaceUvRegion.ReadAuthoredGuide(uv) : null;
                if (authored is null || authored.DomainStart != other.Interval.Min || authored.DomainEnd != other.Interval.Max)
                    throw CannotFollowRefitSide(edge, use.Face);
                boundary[j] = new(new(other.Curve, other.Interval, trim.IsReversed), authored, other.Tolerance);
            }

            if (!SurfaceParameterCurves.TryRecoverFittedLoop(neighbor.Surface, boundary, out var fitted,
                    Tolerance, neighbor.Surface.ActiveSurfaceBounds) || fitted[use.TrimIndex] is not ICurve3d replacement)
                throw CannotFollowRefitSide(edge, use.Face);
            for (var j = 0; j < boundary.Length; j++)
                if (j != use.TrimIndex && !ReferenceEquals(boundary[j].AuthoredCurve, fitted[j]))
                    throw CannotFollowRefitSide(edge, use.Face);
            return replacement;
        }
    }

    private static NotSupportedException CannotFollowRefitSide(BrepEdgeId edge, BrepFaceId face) =>
        new($"The space cannot hold edge {edge.Index} and face {face.Index} cannot follow it within body tolerance.");
}
