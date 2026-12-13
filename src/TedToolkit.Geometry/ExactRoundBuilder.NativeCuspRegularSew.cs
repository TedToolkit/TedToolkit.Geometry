// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the regular revolution's analytic trim and redrop from
// topology/face/p1.rs::shrink_geometry_notifying and
// surface/surf_of_revolution/p2.rs::trim_with_domain_using.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    internal sealed record NativeCuspRegularSew(BrepFace Round, BrepFace Cliff, NativeCuspSewBoundary RoofRail,
        NativeCuspSewBoundary BossRail, NativeCuspSewBoundary FarSection, NativeCuspSewBoundary JoinSection);

    internal static bool TryPrepareNativeCuspRegularSew(Brep lead, NativeCuspRegularRound regular,
        BSplineSurface raw, BSplineSurface continuedCliff, NativeCuspRegularEnd cut, BSplineSurface transition,
        double radius, double fit, CancellationToken cancellationToken, [NotNullWhen(true)] out NativeCuspRegularSew? geometry)
    {
        geometry = null;
        cancellationToken.ThrowIfCancellationRequested();
        var rawDomain = raw.ActiveSurfaceBounds;
        var sectionClock = new ParameterInterval(cut.Cut.DomainStart, cut.Cut.DomainEnd);
        var bossU = cut.RoundTrim.Evaluate(sectionClock.Min).X;
        var roofU = cut.RoundTrim.Evaluate(sectionClock.Max, SplineKnotSide.Left).X;
        var domain = new Bounds2d(bossU, rawDomain.V.Min, rawDomain.U.Max, rawDomain.V.Max);
        var oldCliff = lead.GetFace(regular.Cliff);
        if (!(rawDomain.U.Min < bossU && bossU < roofU && roofU < rawDomain.U.Max) ||
            lead.GetFace(regular.Roof).Plane is not { } roofPlane || oldCliff.Plane is not { } cliffPlane ||
            transition.ActiveSurfaceBounds is not { Width: > 0, Height: > 0 } triangle)
            return false;
        foreach (var point in cut.RoundTrim.ControlPoints)
            if (point.X < bossU || point.X > roofU)
                return false;

        // The chart changed when the sweep was rebuilt on the retained analytic
        // arc, but the 3D rail curves keep the original full sweep clocks.
        var shrunken = regular.Patch.Surface.Reparameterize(domain);
        var roofClock = new ParameterInterval(roofU, rawDomain.U.Max);
        var bossClock = new ParameterInterval(bossU, rawDomain.U.Max);
        var roof = raw.CreateIsoCurveAtV(rawDomain.V.Min, roofClock);
        var boss = raw.CreateIsoCurveAtV(rawDomain.V.Max, bossClock);
        var join = raw.CreateIsoCurveAtU(rawDomain.U.Max);
        var joinClock = new ParameterInterval(join.DomainStart, join.DomainEnd);
        var wall = lead.GetFace(regular.Boss).Surface;
        if (!Redrop(shrunken, roof, roofClock, out var roundRoof) || !Redrop(shrunken, boss, bossClock, out var roundBoss) ||
            !Redrop(shrunken, cut.Cut, sectionClock, out var roundCut) || !Redrop(shrunken, join, joinClock, out var roundJoin) ||
            !Redrop(wall, boss, bossClock, out var wallBoss))
            return false;

        var planarTrim = new BSplineCurve(roof.Degree, roof.ControlPoints.ToArray().Select(point =>
        {
            var uv = roofPlane.GetParameters(point);
            return new Point3d(uv.X, uv.Y, 0);
        }).ToArray(), roof.Knots, roof.Weights);
        var transitionJoin = new BSplineCurve(1,
            [new(triangle.U.Max, triangle.V.Min, 0), new(triangle.U.Min, triangle.V.Min, 0)],
            [joinClock.Min, joinClock.Min, joinClock.Max, joinClock.Max]);

        var center = regular.Patch.Centerline.Circle.Evaluate(0);
        var roofFoot = regular.Patch.FirstRail.Circle.Evaluate(0);
        var planeNormal = roofPlane.AxisU.Cross(roofPlane.AxisV);
        if (!wall.TryReadNativeStepMinimizeFeet(regular.CliffBoss, wall.ActiveSurfaceBounds, fit / 100,
                providerHasRationalNet: true, out var bossFeet) || bossFeet is not [var uvBoss])
            return false;
        var (pointBoss, du, dv) = wall.EvaluateWithDerivatives(uvBoss.X, uvBoss.Y);
        var signedRoof = Math.CopySign(radius, center.OffsetFrom(roofFoot).Dot(planeNormal));
        var signedBoss = Math.CopySign(radius, center.OffsetFrom(pointBoss).Dot(du.Cross(dv)));
        var definition = new ExactRoundFaceLabel(ExactRoundClass.Circle,
            new(BlendSupportKind.Plane, lead.GetFace(regular.Roof).NurbsForm, roofPlane.GetParameters(roofFoot), signedRoof),
            new(BlendSupportKind.Cone, lead.GetFace(regular.Boss).NurbsForm, uvBoss, signedBoss), radius, center, lead.Tolerance,
            true, false, null, new(0, 1, SurfaceParameterAxis.U), ExactRoundNetKind.Revolution);
        if (!CertifyExactRoundForm(definition, shrunken))
            return false;

        var zone = fit;
        geometry = new(new BrepFace(shrunken, [], false, surfaceLabel: definition),
            new BrepFace(cliffPlane, continuedCliff.ActiveSurfaceBounds, [], oldCliff.FirstSideIsReversed, oldCliff.MassAttribute)
                .WithTolerance(oldCliff.Tolerance),
            new(Edge(roof, roofClock, regular.Patch.FirstRail.Circle), roundRoof, planarTrim),
            new(Edge(boss, bossClock, regular.Patch.SecondRail.Circle), roundBoss, wallBoss),
            new(Edge(cut.Cut, sectionClock), roundCut, cut.CliffTrim),
            new(Edge(join, joinClock), roundJoin, transitionJoin));
        return true;

        bool Redrop(BSplineSurface face, BSplineCurve source, ParameterInterval interval,
            [NotNullWhen(true)] out BSplineCurve? trim)
        {
            trim = null;
            if (!face.TryRedropNativeBlendBoundary(source, interval, fit, cancellationToken, out var drop))
                return false;
            trim = drop.Trace.ParameterCurve;
            return true;
        }

        BrepEdge Edge(BSplineCurve curve, ParameterInterval interval, ICurve3d? label = null) =>
            new(curve, interval, null, null) { Tolerance = zone, CurveLabel = label };
    }
}
