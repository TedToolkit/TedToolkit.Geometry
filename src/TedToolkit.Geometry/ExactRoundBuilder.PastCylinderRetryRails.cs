// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts the offset intersection and independently extended rails in solidcore/src/blend/fillet_solver/p4.rs
// and the End region in blend/fillet_corner/topology/end_smooth.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    internal sealed record CylinderRetryContactRail(BSplineCurve Curve, BSplineCurve Parameters, BSplineSurface LiftSupport,
        double LiftGap, CurvePlaneIntersection End);

    internal sealed record CylinderRetryBranch(BSplineCurve Center, CurvePlaneIntersection CenterEnd, double TransitionParameter,
        CylinderRetryContactRail Wall, CylinderRetryContactRail Pocket);

    internal sealed record CylinderRetryRails(CylinderRetryBranch Curved, CylinderRetryBranch Flat, double TransitionGap);

    internal static bool TryFitCylinderRetryStockTrim(CylinderRetryContactRail rail, double transitionParameter, BrepFace face,
        double tolerance, [NotNullWhen(true)] out BSplineCurve? parameters, out double liftGap,
        CancellationToken cancellationToken = default)
    {
        parameters = null;
        liftGap = 0;
        var end = rail.End.Parameters.Min;
        var range = new ParameterInterval(Math.Min(end, transitionParameter), Math.Max(end, transitionParameter));
        var support = face.Surface;
        var domain = support.ActiveSurfaceBounds;
        if (!(range.Length > 0 && tolerance > 0 && double.IsFinite(tolerance)))
            return false;
        try
        {
            // The authored face can use a different angular layout than the transported SSI chart.
            // A drop proposes its UV trace; the whole-interval correspondence supplies the proof.
            if (support.DropCurve(rail.Curve, SurfaceCurveDropBranchSelection.Closest, tolerance / 8, range, domain,
                    keepDistant: false, cancellationToken: cancellationToken) is not [var drop] ||
                !CurveGapQueries.TryBoundLiftGapInDomain(rail.Curve, drop.Trace.ParameterCurve, support, domain, range,
                    tolerance, cancellationToken, out var gap, allowPolynomialTaylor: true))
                return false;
            parameters = drop.Trace.ParameterCurve;
            liftGap = gap;
            return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }
    }

    internal static CylinderRetryRails? TryBuildCylinderRetryRails(SphereRadialIntersection curved, SpherePlaneIntersection flat,
        CylinderSurface3d cylinder, SphereSurface3d sphere, PlanarSurface3d plane, PlanarSurface3d offsetPlane, Bounds2d offsetPlaneWindow,
        Plane3d nearEnd, Plane3d farEnd, Point3d transition, double radius, double tolerance, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (!(radius > 0 && radius < cylinder.Radius && tolerance > 0 && double.IsFinite(tolerance)) ||
            curved.Arcs is not [var curvedArc] || flat.Arcs is not [var flatArc] || !curved.Points.IsEmpty || !flat.Points.IsEmpty ||
            curved.Radial.Label is not CylinderFaceLabel radial || curved.Sphere.Label is not SphereFaceLabel curvedSphere ||
            flat.Sphere.Label is not SphereFaceLabel flatSphere)
            return null;
        try
        {
            var match = tolerance / 32;
            if (!(radial.Radius > 0 && curvedSphere.Radius > sphere.Radius && flatSphere.Radius > sphere.Radius) ||
                Math.Abs(cylinder.Radius - radial.Radius - radius) > match ||
                Math.Abs(curvedSphere.Radius - sphere.Radius - radius) > match || curvedSphere.Radius != flatSphere.Radius ||
                !TryBoundRetryPointGap(radial.Frame.Origin, cylinder.Frame.Origin, match, out _) ||
                !TryBoundRetryPointGap(curvedSphere.Frame.Origin, sphere.Frame.Origin, match, out _) ||
                !TryBoundRetryPointGap(flatSphere.Frame.Origin, sphere.Frame.Origin, match, out _) ||
                !TryReadRetryPlaneMap(plane, offsetPlane, radius, match, out var planeMap))
                return null;

            var cylinderMap = Brep.CreateRadialScale(cylinder.Frame, cylinder.Radius / radial.Radius);
            var factor = sphere.Radius / curvedSphere.Radius;
            var sphereMap = Transform3d.CreateUniformScale(sphere.Frame.Origin, factor);
            var curvedWall = MapRetryContactRail(curvedArc.Curve, curvedArc.RadialParameters, curved.Radial.Spline, cylinderMap,
                cylinder, curvedArc.RadialLiftDeviationBound, nearEnd, tolerance, cancellationToken);
            var curvedPocket = MapRetryContactRail(curvedArc.Curve, curvedArc.SphereParameters, curved.Sphere.Spline, sphereMap,
                sphere, curvedArc.SphereLiftDeviationBound, nearEnd, tolerance, cancellationToken);
            var flatWall = MapRetryContactRail(flatArc.Curve, flatArc.PlaneParameters, offsetPlane.CreatePatch(offsetPlaneWindow), planeMap,
                plane, flatArc.LiftDeviationBound, farEnd, tolerance, cancellationToken);
            var flatPocket = MapRetryContactRail(flatArc.Curve, flatArc.SphereParameters, flat.Sphere.Spline, sphereMap,
                sphere, flatArc.LiftDeviationBound, farEnd, tolerance, cancellationToken);
            if (curvedWall is null || curvedPocket is null || flatWall is null || flatPocket is null ||
                !TryReadRetryPlaneRoot(curvedArc.Curve, nearEnd, tolerance, out var curvedRoot) ||
                !TryReadRetryPlaneRoot(flatArc.Curve, farEnd, tolerance, out var flatRoot) ||
                !TryReadRetryTransition(curvedArc.Curve, transition, tolerance, out var curvedAt, out var curvedPoint) ||
                !TryReadRetryTransition(flatArc.Curve, transition, tolerance, out var flatAt, out var flatPoint) ||
                !TryBoundRetryPointGap(curvedPoint, flatPoint, tolerance, out var transitionGap) ||
                !TryBoundRetryPointGap(curvedPocket.Curve.Evaluate(curvedAt), flatPocket.Curve.Evaluate(flatAt), tolerance, out _) ||
                !TryBoundRetryPointGap(curvedWall.Curve.Evaluate(curvedAt), flatWall.Curve.Evaluate(flatAt), tolerance, out _))
                return null;

            return new(new(curvedArc.Curve, curvedRoot, curvedAt, curvedWall, curvedPocket),
                new(flatArc.Curve, flatRoot, flatAt, flatWall, flatPocket), transitionGap);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return null;
        }
    }

    private static CylinderRetryContactRail? MapRetryContactRail(BSplineCurve center, BSplineCurve parameters, BSplineSurface offsetForm,
        Transform3d map, ISurface3d originalSupport, double originalGap, Plane3d end, double tolerance, CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (parameters.DomainStart != center.DomainStart || parameters.DomainEnd != center.DomainEnd ||
            !(originalGap >= 0 && double.IsFinite(originalGap)) || !RetryHasPositiveWeights(center.Weights) ||
            !RetryHasPositiveWeights(offsetForm.Weights) || !center.TryTransformAffineCertified(map, out var rail, out var curveRoundoff))
            return null;

        var lift = offsetForm.Transform(map);
        var formRoundoff = 0d;
        for (var i = 0; i < lift.ControlPoints.Length; i++)
        {
            var p = offsetForm.ControlPoints[i];
            var exact = new RoundedVector3d(map.Origin) + new RoundedVector3d(map.XAxis) * p.X +
                new RoundedVector3d(map.YAxis) * p.Y + new RoundedVector3d(map.ZAxis) * p.Z;
            formRoundoff = Math.Max(formRoundoff, (exact - new RoundedVector3d(lift.ControlPoints[i])).ScaledLength().High);
        }

        // Both affine images keep their original knots and positive weights. A Frobenius norm upper
        // bound covers the mapped SSI lift gap, and the largest control discrepancy bounds each map's rounding.
        var square = new RoundedVector3d(map.XAxis).LengthSquared() + new RoundedVector3d(map.YAxis).LengthSquared() +
            new RoundedVector3d(map.ZAxis).LengthSquared();
        var norm = Math.BitIncrement(Math.Sqrt(square.High));
        var liftGap = ((RoundedInterval)originalGap * norm + curveRoundoff + formRoundoff).High;
        if (!(liftGap <= tolerance) || !RetryLiftMatchesSupport(lift, originalSupport, tolerance, cancellationToken) ||
            !TryReadRetryPlaneRoot(rail, end, tolerance, out var root))
            return null;
        return new(rail, parameters, lift, liftGap, root);
    }

    private static bool RetryLiftMatchesSupport(BSplineSurface lift, ISurface3d support, double tolerance, CancellationToken cancellationToken) =>
        support is PlanarSurface3d
            ? lift.IsWithinStripSupport(lift.ActiveSurfaceBounds, support, 0, tolerance / 32, cancellationToken)
            : lift.LiesOnAnalyticSupport(support);

    private static bool TryReadRetryPlaneMap(PlanarSurface3d original, PlanarSurface3d offset, double radius,
        double tolerance, out Transform3d map)
    {
        map = default;
        if (!original.AxisU.Cross(original.AxisV).TryNormalizeDirection(out var normal) ||
            !offset.AxisU.Cross(offset.AxisV).TryNormalizeDirection(out var offsetNormal) ||
            normal.Cross(offsetNormal).Length * radius > tolerance)
            return false;
        var signed = original.Origin.GetSignedProjection(offset.Origin, normal);
        if (Math.Abs(Math.Abs(signed) - radius) > tolerance)
            return false;
        map = Transform3d.Identity.Translate(normal.Scale(signed));
        return true;
    }

    private static bool TryReadRetryTransition(BSplineCurve center, Point3d transition, double tolerance,
        out double parameter, out Point3d point)
    {
        parameter = 0;
        point = default;
        var first = center.Evaluate(center.DomainStart, SplineKnotSide.Right);
        var last = center.Evaluate(center.DomainEnd, SplineKnotSide.Left);
        var atStart = TryBoundRetryPointGap(first, transition, tolerance, out _);
        if (atStart == TryBoundRetryPointGap(last, transition, tolerance, out _))
            return false;
        (parameter, point) = atStart ? (center.DomainStart, first) : (center.DomainEnd, last);
        return true;
    }

    private static bool TryReadRetryPlaneRoot(BSplineCurve curve, Plane3d end, double tolerance, out CurvePlaneIntersection root)
    {
        root = default;
        if (!end.Normal.TryNormalizeDirection(out var normal) || curve.IntersectPlane(new(end.Origin, normal)) is not [var hit] ||
            hit.IsRange || !(curve.DomainStart < hit.Parameters.Min && hit.Parameters.Min < curve.DomainEnd) ||
            !SurfaceCertification.TryReadGapCurveJet(curve, hit.Parameters.Min, 1, hit.Side, out var at) ||
            !SurfaceCertification.TryReadGapCurveJet(curve, curve.DomainStart, 0, SplineKnotSide.Right, out var first) ||
            !SurfaceCertification.TryReadGapCurveJet(curve, curve.DomainEnd, 0, SplineKnotSide.Left, out var last))
            return false;
        var reference = new RoundedVector3d(end.Origin);
        var direction = new RoundedVector3d(normal);
        var before = (first.Position - reference).Dot(direction);
        var after = (last.Position - reference).Dot(direction);
        var slope = at.First.Dot(direction);
        var slack = tolerance / 32;
        if (!((at.Position - reference).Dot(direction).Magnitude <= slack &&
            (before.High < -slack && after.Low > slack && slope.Low > 0 ||
             before.Low > slack && after.High < -slack && slope.High < 0)))
            return false;
        root = hit;
        return true;
    }

    private static bool TryBoundRetryPointGap(Point3d a, Point3d b, double within, out double gap) =>
        CurveGapQueries.TryBoundPointDistance(a, b, out gap) && gap <= within;

    private static bool RetryHasPositiveWeights(ReadOnlySpan<double> weights)
    {
        foreach (var weight in weights)
            if (!(weight > 0 && double.IsFinite(weight)))
                return false;
        return true;
    }
}
