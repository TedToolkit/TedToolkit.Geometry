// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts the rolling surface and oblique ends in fillet_geom/surface_plane_curve.rs.

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    internal sealed record CylinderRetryRollingPatch(ProceduralBlendSurface3d Surface, BSplineCurve WallParameters,
        BSplineCurve PocketParameters, BSplineCurve TransitionParameters, SurfacePlaneSectionTrace End,
        double WallLift, double PocketLift, double TransitionLift, double EndSurfaceLift, double EndPlaneLift);

    internal sealed record CylinderRetryRollingPatches(BSplineCurve Transition, CylinderRetryRollingPatch Near,
        CylinderRetryRollingPatch Far);

    internal static CylinderRetryRollingPatches? TryPrepareCylinderRetryRollingPatches(Brep body, PreparedCylinderRetry retry,
        CylinderRetrySupportCuts cuts, double radius, double tolerance, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (!(radius > 0 && double.IsFinite(radius) && tolerance > 0 && double.IsFinite(tolerance)) ||
            body.GetFace(retry.PocketFace).SurfaceLabel is not SphereFaceLabel sphere)
            return null;
        try
        {
            var transition = ReadRetrySharedSection(retry, sphere, radius, tolerance / 8);
            if (transition is null)
                return null;
            var near = TryBuildRetryRollingPatch(retry.Rails.Curved, cuts.Near, transition, radius, tolerance, cancellationToken);
            if (near is null)
                return null;
            var far = TryBuildRetryRollingPatch(retry.Rails.Flat, cuts.Far, transition, radius, tolerance, cancellationToken);
            return far is null ? null : new(transition, near, far);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return null;
        }
    }

    private static BSplineCurve? ReadRetrySharedSection(PreparedCylinderRetry retry, SphereFaceLabel sphere, double radius, double reach)
    {
        var center = retry.CenterTransition;
        if (!retry.Far.Radial.TryNormalizeDirection(out var wall) ||
            !center.OffsetFrom(sphere.Frame.Origin).TryNormalizeDirection(out var sphereOut))
            return null;
        var pocket = sphereOut.Scale(-1);
        var angle = wall.AngleTo(pocket);
        if (!(angle > MinimumSectionAngle && angle < Math.PI - MinimumSectionAngle))
            return null;
        var arc = CreateRetryRollingSectionClock(center, wall, pocket, radius);
        var start = arc.Evaluate(arc.DomainStart);
        var end = arc.Evaluate(arc.DomainEnd, SplineKnotSide.Left);
        foreach (var branch in new[] { retry.Rails.Curved, retry.Rails.Flat })
            if (!TryBoundRetryPointGap(branch.Wall.Curve.Evaluate(branch.TransitionParameter), start, reach, out _) ||
                !TryBoundRetryPointGap(branch.Pocket.Curve.Evaluate(branch.TransitionParameter), end, reach, out _))
                return null;
        return arc;
    }

    private static CylinderRetryRollingPatch? TryBuildRetryRollingPatch(CylinderRetryBranch branch, CylinderRetryEndCuts ends,
        BSplineCurve transition, double radius, double tolerance, CancellationToken cancellationToken)
    {
        var wallEnd = branch.Wall.End;
        var pocketEnd = branch.Pocket.End;
        var wallClock = wallEnd.Parameters.Min;
        var pocketClock = pocketEnd.Parameters.Min;
        var along = branch.TransitionParameter;
        if (wallClock != ends.Wall.RailParameter || pocketClock != ends.Pocket.RailParameter ||
            wallClock == along || pocketClock == along || Math.Sign(wallClock - along) != Math.Sign(pocketClock - along) ||
            !TryReadRetryRollingSupport(branch.Wall, branch.Center, along, radius, tolerance / 8, out var first, out var wallSeed) ||
            !TryReadRetryRollingSupport(branch.Pocket, branch.Center, along, radius, tolerance / 8, out var second, out var pocketSeed))
            return null;

        var definition = CreateCircularRoundSurface(first, second, branch.Center, wallSeed, pocketSeed, tolerance: tolerance / 32);
        if (!definition.TryCreateSplineForm(tolerance / 8, out var form))
            return null;
        var wallParameters = IsoRail(wallClock, 0);
        var pocketParameters = IsoRail(pocketClock, 1);
        var transitionClock = new ParameterInterval(transition.DomainStart, transition.DomainEnd);
        var transitionParameters = AffineTrim(new(along, 0, 0), new(along, 1, 0), transitionClock);
        if (!ReadIsoLift(branch.Wall.Curve, wallParameters, 0, fixedU: false, out var wallLift) ||
            !ReadIsoLift(branch.Pocket.Curve, pocketParameters, 1, fixedU: false, out var pocketLift) ||
            !ReadIsoLift(transition, transitionParameters, along, fixedU: true, out var transitionLift) ||
            ReadRetryObliqueRib(definition, form, branch, ends, tolerance, cancellationToken) is not { } rib)
            return null;
        return new(form, wallParameters, pocketParameters, transitionParameters, rib.Trace, wallLift, pocketLift,
            transitionLift, rib.SurfaceLift, rib.PlaneLift);

        bool ReadIsoLift(BSplineCurve spatial, BSplineCurve guide, double fixedParameter, bool fixedU, out double lift)
        {
            var chart = form.NurbsForm;
            var iso = fixedU ? chart.CreateIsoCurveAtU(fixedParameter) : chart.CreateIsoCurveAtV(fixedParameter);
            var window = new ParameterInterval(guide.DomainStart, guide.DomainEnd);
            return TryCertifyRoundIsocurve(spatial, iso, window, form, tolerance, cancellationToken, out lift) ||
                TryCertifyRetryRollingLift(spatial, guide, form, tolerance, cancellationToken, out lift);
        }

        BSplineCurve IsoRail(double end, double v)
        {
            var clock = new ParameterInterval(Math.Min(end, along), Math.Max(end, along));
            return AffineTrim(new(clock.Min, v, 0), new(clock.Max, v, 0), clock);
        }

        static BSplineCurve AffineTrim(Point3d first, Point3d last, ParameterInterval clock) =>
            new(1, [first, last], [clock.Min, clock.Min, clock.Max, clock.Max]);
    }

    private static bool TryReadRetryRollingSupport(CylinderRetryContactRail rail, BSplineCurve leader, double transition,
        double radius, double reach, out RollingBallSupport support, out ICurve2d seed)
    {
        support = default;
        seed = null!;
        var baseForm = rail.LiftSupport;
        var t = rail.Parameters.Evaluate(transition);
        if (!baseForm.TryEvaluateNormal(t.X, t.Y, out var normal))
            return false;
        var foot = baseForm.Evaluate(t.X, t.Y);
        var offset = leader.Evaluate(transition).OffsetFrom(foot);
        var signed = Math.CopySign(radius, offset.Dot(normal));
        if (offset.Subtract(normal.Scale(signed)).Length > reach)
            return false;

        var chart = rail.Parameters;
        if (chart.Weights.IsEmpty)
        {
            var points = Array.ConvertAll(chart.ControlPoints.ToArray(), p => new Point2d(p.X, p.Y));
            seed = new BSplineCurve2d(chart.Degree, points, chart.Knots);
        }
        else
        {
            var controls = new HomogeneousPoint2d[chart.ControlPoints.Length];
            for (var i = 0; i < controls.Length; i++)
            {
                var p = chart.ControlPoints[i];
                var weight = chart.Weights[i];
                if (!(weight > 0))
                    return false;
                controls[i] = new(new Vector2d(p.X * weight, p.Y * weight), weight);
            }
            seed = new HomogeneousBSplineCurve2d(chart.Degree, controls, chart.Knots);
        }
        support = new(baseForm, signed);
        return true;
    }

    private sealed record RetryObliqueRib(SurfacePlaneSectionTrace Trace, double SurfaceLift, double PlaneLift);

    private static RetryObliqueRib? ReadRetryObliqueRib(CircularRoundSurface3d definition, ProceduralBlendSurface3d form,
        CylinderRetryBranch branch, CylinderRetryEndCuts ends, double tolerance, CancellationToken cancellationToken)
    {
        var a = branch.Wall.End;
        var b = branch.Pocket.End;
        var wallUv = new Point3d(a.Parameters.Min, 0, 0);
        var pocketUv = new Point3d(b.Parameters.Min, 1, 0);
        var domain = form.Domain;
        if (!TryBoundRetryPointGap(ends.Wall.Curve.Evaluate(ends.Wall.Curve.DomainEnd, SplineKnotSide.Left), a.Point, tolerance / 16, out _) ||
            !TryBoundRetryPointGap(ends.Pocket.Curve.Evaluate(ends.Pocket.Curve.DomainEnd, SplineKnotSide.Left), b.Point, tolerance / 16, out _))
            return null;
        if (!SurfaceIntersections.TryTraceSurfacePlaneSectionWithFixedVEnds(definition, definition.Domain, ends.Plane,
                a.Point, new(wallUv.X, wallUv.Y), b.Point, new(pocketUv.X, pocketUv.Y), tolerance / 8, cancellationToken,
                out var section) && !SurfaceIntersections.TryTraceSurfacePlaneSection(definition, definition.Domain, ends.Plane,
                a.Point, b.Point, out section, tolerance: tolerance / 8, cancellationToken: cancellationToken))
            return null;

        // The true section march proposes a branch. Its U coordinates at the two rails
        // are independent. Preserve both physical contact witnesses and certify the fit
        // after binding their exact individual UV and spatial endpoints.
        var curve = ReplaceRetryCutEnds(section.Curve, a.Point, b.Point);
        var trim = ReplaceRetryCutEnds(section.SurfaceParameters, wallUv, pocketUv);
        var planeTrim = ProjectRetryCut(curve, ends.Plane);
        var previous = 0d;
        foreach (var control in trim.ControlPoints)
        {
            if (!(control.Y >= previous && domain.U.Contains(control.X) && domain.V.Contains(control.Y)))
                return null;
            previous = control.Y;
        }
        var range = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
        var cap = ends.Plane.CreatePatch(ends.Domain);
        if (!TryCertifyRetryRollingLift(curve, trim, form, tolerance, cancellationToken, out var surfaceLift) ||
            !CurveGapQueries.TryBoundLiftGapInDomain(curve, planeTrim, cap, ends.Domain, range, tolerance,
                cancellationToken, out var planeLift, allowPolynomialTaylor: true))
            return null;
        return new(new(curve, trim, planeTrim), surfaceLift, planeLift);
    }

    private static bool TryCertifyRetryRollingLift(BSplineCurve spatial, BSplineCurve parameters, ProceduralBlendSurface3d form,
        double tolerance, CancellationToken cancellationToken, out double total)
    {
        total = 0;
        var limit = ((RoundedInterval)tolerance).TightSubtract(form.FormDeviationBound).Low;
        var interval = new ParameterInterval(parameters.DomainStart, parameters.DomainEnd);
        if (!(limit > 0) ||
            !CurveGapQueries.TryBoundLiftGapInDomain(spatial, parameters, form.NurbsForm, form.Domain, interval, limit,
                cancellationToken, out var lift, allowPolynomialTaylor: true, usePolynomialPieces: true))
            return false;
        total = ((RoundedInterval)lift).TightAdd(form.FormDeviationBound).High;
        return total <= tolerance;
    }
}
