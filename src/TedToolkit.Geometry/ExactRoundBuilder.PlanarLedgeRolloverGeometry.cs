// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the tangent plane branch of blend_corner/rollover/geometry.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    internal sealed record PlanarLedgeRolloverSection(BSplineCurve Curve, BSplineCurve TorusParameters,
        BSplineCurve OwnerParameters, BrepFace Owner);

    internal sealed record PlanarLedgeRolloverGeometry(SurfaceSplineForm Torus, PlanarLedgeRolloverSection Cliff,
        PlanarLedgeRolloverSection Front);

    // The axis points from the front along the selected convex guide. The two sections are
    // detached from topology and keep the original plane parameters used by the held loops.
    internal static bool TryPreparePlanarLedgeRolloverGeometry(Point3d corner, Vector3d axis, Vector3d up,
        double convexRadius, double concaveRadius, BrepFace cliff, BrepFace front, double tolerance,
        CancellationToken token, [NotNullWhen(true)] out PlanarLedgeRolloverGeometry? geometry)
    {
        geometry = null;
        token.ThrowIfCancellationRequested();
        var major = convexRadius + concaveRadius;
        if (!(tolerance > 0 && double.IsFinite(tolerance) && convexRadius > 8 * tolerance &&
              concaveRadius > 8 * tolerance && double.IsFinite(major)) ||
            cliff.Plane is not { } cliffPlane || front.Plane is not { } frontPlane ||
            !up.TryNormalizeDirection(out var vertical) ||
            !Frame3d.TryCreateFromStep(corner, axis, vertical, out var axes) ||
            !TryReadPlaneNormal(cliffPlane, out var cliffNormal) || !TryReadPlaneNormal(frontPlane, out var frontNormal))
            return false;

        var alignmentBudget = tolerance / 8;
        if (Math.Abs(axes.ZAxis.Dot(vertical)) * major > alignmentBudget ||
            cliffNormal.Cross(axes.YAxis).Length * major > alignmentBudget ||
            frontNormal.Cross(axes.ZAxis).Length * major > alignmentBudget ||
            Math.Abs(corner.OffsetFrom(cliffPlane.Origin).Dot(cliffNormal)) > alignmentBudget ||
            Math.Abs(corner.OffsetFrom(frontPlane.Origin).Dot(frontNormal)) > alignmentBudget)
            return false;

        // The front intersection is on the lower owner only while its exit lies strictly below the seam.
        var rise = Math.Sqrt(concaveRadius) * Math.Sqrt(major + convexRadius);
        if (!(rise > 8 * tolerance && convexRadius - rise > 8 * tolerance))
            return false;

        try
        {
            var origin = corner.Along(axes.YAxis, -convexRadius).Along(axes.XAxis, -convexRadius)
                .Along(axes.ZAxis, concaveRadius);
            if (!Frame3d.TryCreateFromStep(origin, axes.ZAxis, axes.XAxis, out var frame))
                return false;
            var torus = SurfaceSplineForm.Create(new TorusFaceLabel(frame, major, concaveRadius, -Math.PI),
                new(0, 0, Math.PI / 2, Math.PI / 2));
            var bounds = torus.ModeledDomain;
            var exitAngle = Math.Atan2(convexRadius, rise);
            var exit = torus.ToSplineParameters(new(exitAngle, Math.PI / 2));
            var frontRange = new ParameterInterval(bounds.U.Min, exit.X);
            var frontCurve = torus.Spline.CreateIsoCurveAtV(exit.Y).Extract(frontRange);
            var frontUv = new BSplineCurve(1, [new(frontRange.Min, exit.Y, 0), new(frontRange.Max, exit.Y, 0)],
                [frontRange.Min, frontRange.Min, frontRange.Max, frontRange.Max]);
            if (!TryPreparePlanarLedgeSection(frontCurve, frontUv, torus, front, tolerance, token, out var frontSection))
                return false;

            var tangent = torus.Spline.Evaluate(bounds.U.Max, bounds.V.Min);
            for (var spans = 16; spans <= 64; spans *= 2)
            {
                var points = new Point3d[3 * spans + 1];
                var parameters = new Point3d[points.Length];
                points[0] = tangent;
                parameters[0] = new(bounds.U.Max, bounds.V.Min, 0);
                for (var i = 1; i < points.Length - 1; i++)
                {
                    token.ThrowIfCancellationRequested();
                    var ruler = rise * (i / (3d * spans));
                    var rho = double.Hypot(convexRadius, ruler);
                    // Factor rho - convexRadius to keep the height regular through the tangency.
                    var height = ruler * Math.Sqrt((major + concaveRadius - rho) / (rho + convexRadius));
                    var point = origin.Along(axes.YAxis, convexRadius).Along(axes.XAxis, ruler).Along(axes.ZAxis, -height);
                    points[i] = point;
                    parameters[i] = EmbedBoreRolloverUv(ReadBoreRolloverTorusUv(torus, point, tolerance / 8));
                }
                points[^1] = frontCurve.ControlPoints[^1];
                parameters[^1] = EmbedBoreRolloverUv(exit);

                var curve = FitBoreRolloverCubics(points, spans);
                var fitted = FitBoreRolloverCubics(parameters, spans);
                if (!BoreRolloverUvsInside(fitted, bounds))
                {
                    // Constrain interpolation controls to the torus rectangle before certifying the entire lift.
                    var controls = fitted.ControlPoints.ToArray();
                    for (var i = 0; i < controls.Length; i++)
                        controls[i] = EmbedBoreRolloverUv(bounds.Clamp(new(controls[i].X, controls[i].Y)));
                    fitted = BSplineCurve.FromControlNet(fitted.Degree, controls, fitted.Knots);
                }
                if (!TryPreparePlanarLedgeSection(curve, fitted, torus, cliff, tolerance, token, out var cliffSection))
                    continue;
                geometry = new(torus, cliffSection, frontSection);
                return true;
            }
            return false;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return false;
        }
    }

    private static bool TryPreparePlanarLedgeSection(BSplineCurve curve, BSplineCurve torusParameters,
        SurfaceSplineForm torus, BrepFace owner, double tolerance, CancellationToken token,
        [NotNullWhen(true)] out PlanarLedgeRolloverSection? section)
    {
        section = null;
        if (owner.Plane is not { } plane || owner.ModeledDomain is not { } oldDomain ||
            !ProvesBoreRolloverLift(curve, torusParameters, torus.Spline, tolerance, token))
            return false;

        var domain = oldDomain;
        var controls = new Point3d[curve.ControlPoints.Length];
        for (var i = 0; i < controls.Length; i++)
        {
            var uv = plane.GetParameters(curve.ControlPoints[i]);
            domain = domain.Include(uv);
            controls[i] = EmbedBoreRolloverUv(uv);
        }
        var ownerParameters = BSplineCurve.FromControlNet(curve.Degree, controls, curve.Knots, curve.Weights);
        if (domain != oldDomain && (owner.SurfaceLabel is not null || owner.ProceduralBlend is not null ||
            owner.ProceduralSweep is not null || owner.ScrewSweepDefinition is not null || owner.DraftedSurface is not null ||
            owner.NativeScrewProvenance is not null))
            return false;
        // Growing the rectangle uses the same plane, loops and parameter coordinates.
        var retained = domain == oldDomain ? owner : new BrepFace(plane, domain, owner.Loops.ToArray(),
            owner.FirstSideIsReversed, owner.MassAttribute).WithTolerance(owner.Tolerance);
        if (!ProvesBoreRolloverLift(curve, ownerParameters, retained.Surface, tolerance, token))
            return false;
        section = new(curve, torusParameters, ownerParameters, retained);
        return true;
    }
}
