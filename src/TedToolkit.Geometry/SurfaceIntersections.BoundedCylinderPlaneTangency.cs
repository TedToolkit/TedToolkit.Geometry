// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the bounded cylinder/plane WR-510 contact in surface/cone/p3.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    // Positive inset places the plane inside the cylinder. The section retains its
    // two original face charts and needs coordinated contacts on neighboring rims.
    internal readonly record struct BoundedCylinderPlaneTangency(SplineSurfaceIntersectionCurve Section, Interval SignedInset,
        LineSegment3d Carrier);

    internal static BoundedCylinderPlaneTangency? ReadBoundedCylinderPlaneTangency(BrepFace cylinderFace, Bounds2d cylinderDomain,
        double cylinderZone, BrepFace planeFace, Bounds2d planeDomain, double planeZone, double tolerance,
        bool cylinderFirst, CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (cylinderFace.SurfaceLabel is not CylinderFaceLabel { Radius: > 0 } cylinder ||
            cylinderFace.Plane is not null || cylinderFace.Loops.IsEmpty || cylinderFace.ProceduralBlend is not null ||
            cylinderFace.ProceduralSweep is not null || cylinderFace.DraftedSurface is not null ||
            cylinderFace.OffsetDefinition is not null ||
            planeFace.Plane is not { } plane || planeFace.Loops.IsEmpty || planeFace.SurfaceLabel is not null ||
            planeFace.ProceduralBlend is not null || planeFace.ProceduralSweep is not null ||
            planeFace.DraftedSurface is not null || planeFace.OffsetDefinition is not null ||
            !double.IsFinite(cylinder.Radius) ||
            !(double.IsFinite(tolerance) && tolerance > 0 && double.IsFinite(cylinderZone) && cylinderZone >= 0 &&
              double.IsFinite(planeZone) && planeZone >= 0))
            return null;

        var zone = Math.Max(cylinderZone, planeZone);
        var represented = cylinderFace.Surface;
        var cylinderBounds = represented.ActiveSurfaceBounds;
        var form = planeFace.NurbsForm;
        if (!(zone > 0 && cylinderDomain.Width > 0 && cylinderDomain.Height > 0 &&
              planeDomain.Width > 0 && planeDomain.Height > 0) || !cylinderDomain.IsBounded || !planeDomain.IsBounded ||
            !cylinderBounds.Contains(cylinderDomain.Min) || !cylinderBounds.Contains(cylinderDomain.Max) ||
            !form.ActiveSurfaceBounds.Contains(planeDomain.Min) || !form.ActiveSurfaceBounds.Contains(planeDomain.Max) ||
            form is not { DegreeU: 1, DegreeV: 1, ControlPointCountU: 2, ControlPointCountV: 2, Weights.IsEmpty: true })
            return null;

        var angularU = represented.DegreeU == 2 && represented.DegreeV == 1 && represented.ControlPointCountV == 2;
        var angularV = represented.DegreeV == 2 && represented.DegreeU == 1 && represented.ControlPointCountU == 2;
        if (angularU == angularV)
            return null;

        try
        {
            var natural = angularU ? represented : represented.SwapUV();
            if (natural.Weights.IsEmpty || natural.ControlPoints.Length > 128 ||
                !natural.LiesOnAnalyticSupport(new CylinderSurface3d(cylinder.Frame, cylinder.Radius)))
                return null;
            for (var i = 0; i < natural.Weights.Length; i += 2)
                if (!(natural.Weights[i] > 0 && natural.Weights[i] == natural.Weights[i + 1]))
                    return null;

            var axis = cylinder.Frame.ZAxis;
            var axisR = new RoundedVector3d(axis);
            var normalR = new RoundedVector3d(plane.AxisU).Cross(new(plane.AxisV));
            var axisLength = axisR.ScaledLength();
            var normalLength = normalR.ScaledLength();
            if (!(axisLength.IsFinite && axisLength.Low > 0 && normalLength.IsFinite && normalLength.Low > 0))
                return null;
            axisR /= axisLength;
            normalR /= normalLength;
            var axialCosine = normalR.Dot(axisR);
            if (axialCosine.Magnitude > CertifiedGeometry.Gamma(64))
                return null;
            var radialScale = (normalR - axisR * axialCosine).ScaledLength();
            if (!(radialScale.IsFinite && radialScale.Low > 0))
                return null;

            var axisOrigin = new RoundedVector3d(cylinder.Frame.Origin);
            var panelOrigin = new RoundedVector3d(plane.Origin);
            var panelSide = (panelOrigin - axisOrigin).Dot(normalR);
            if (!panelSide.IsFinite || (panelSide.Low <= 0 && panelSide.High >= 0))
                return null;
            var normal = panelSide.Low > 0 ? plane.Normal : plane.Normal.Scale(-1);
            if (panelSide.High < 0)
                normalR *= (Interval)(-1);
            if (!normal.Subtract(axis.Scale(normal.Dot(axis))).TryNormalizeDirection(out var radial))
                return null;
            var radialR = (normalR - axisR * normalR.Dot(axisR)) / radialScale;

            var angles = angularU ? cylinderDomain.U : cylinderDomain.V;
            var heights = angularU ? cylinderDomain.V : cylinderDomain.U;
            var ring = natural.CreateIsoCurveAtV(heights.Midpoint, angles);
            var first = ring.Evaluate(angles.Min);
            var ringCenter = cylinder.Frame.Origin.Along(axis, first.OffsetFrom(cylinder.Frame.Origin).Dot(axis));
            if (!Frame3d.TryReadOrthonormalAxes(ringCenter, cylinder.Frame.XAxis, cylinder.Frame.YAxis, out var ringFrame) ||
                ConicSectionForm.FromSpline(new Circle3d(ringFrame, cylinder.Radius), ring) is null)
                return null;
            var ideal = ringCenter.Along(radial, cylinder.Radius);
            var scale = Math.Max(cylinder.Radius, Math.Max(ringCenter.MaximumMagnitude, plane.Origin.MaximumMagnitude));
            var clockReach = Math.BitIncrement(CertifiedGeometry.Gamma(128) * scale);
            if (!(clockReach > 0 && clockReach <= tolerance / 128))
                return null;

            // Intersect the represented ring with the meridian through the tangent ray.
            // Only a unique contact on that ray owns a station in this original sweep.
            double? clockU = null;
            foreach (var hit in ring.IntersectPlane(new(ringCenter, axis.Cross(radial)), coplanarTolerance: clockReach))
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (hit.IsRange)
                    return null;
                var u = hit.Parameters.Min;
                if (!angles.Contains(u) ||
                    !CurveGapQueries.TryBoundPointDistance(ring.Evaluate(u, hit.Side), ideal, out var gap) || gap > clockReach)
                    continue;
                if (clockU is { } other && other != u)
                    return null;
                clockU = u;
            }
            if (clockU is not { } station)
                return null;

            var ruler = natural.CreateIsoCurveAtU(station, heights);
            if (ruler is not { Degree: 1, ControlPoints.Length: 2 } ||
                !ruler.Weights.IsEmpty && !(ruler.Weights[0] > 0 && ruler.Weights[0] == ruler.Weights[1]))
                return null;
            if (!AgreesWithGenerator(ruler.ControlPoints[0]) || !AgreesWithGenerator(ruler.ControlPoints[^1]))
                return null;
            var start = ProjectToPlane(plane, ruler.ControlPoints[0]);
            var end = ProjectToPlane(plane, ruler.ControlPoints[^1]);
            var uvRoundoff = FaceUvRegion.ReadResolution(planeDomain);
            var (u0, u1) = HoldBoundary(planeDomain.U, start.X, end.X, uvRoundoff);
            var (v0, v1) = HoldBoundary(planeDomain.V, start.Y, end.Y, uvRoundoff);
            var lo = 0d;
            var hi = 1d;
            if (!ClipSegmentAxis(planeDomain.U, u0, u1 - u0, ref lo, ref hi) ||
                !ClipSegmentAxis(planeDomain.V, v0, v1 - v0, ref lo, ref hi) || !(lo < hi))
                return null;
            var axialWindow = new ParameterInterval(heights.Evaluate(lo), heights.Evaluate(hi));
            if (!(axialWindow.Length > 0 && heights.Contains(axialWindow.Min) && heights.Contains(axialWindow.Max)))
                return null;
            // The new generator has its own bare line clock. Its cylinder UVs
            // still carry the original surface coordinates, including the true heights.
            var clock = new ParameterInterval(0, 1);
            var guide = ruler.Extract(axialWindow).Reparameterize(clock);
            var carrier = new LineSegment3d(guide.ControlPoints[0], guide.ControlPoints[^1]);
            var signedInset = InsetAt(guide.ControlPoints[0]).Hull(InsetAt(guide.ControlPoints[^1]));
            var endpointScale = Math.Max(scale, Math.Max(carrier.Start.MaximumMagnitude, carrier.End.MaximumMagnitude));
            if (!signedInset.IsFinite || !CoincidenceTolerance.IsWithinContact(signedInset.High, zone, endpointScale) ||
                !CoincidenceTolerance.IsWithinContact(-signedInset.Low, tolerance, endpointScale))
                return null;

            // The face-zone test selects the candidate. Prove its actual plane lift
            // separately, including the clipped chart coordinates and represented form.
            var capDebit = Brep.BoundEdgeTrimPlaneForm(plane, form);
            var planeLimit = CoincidenceTolerance.GetReach(Math.Min(zone, tolerance), 0, endpointScale, 0);
            var planeRoom = ((Interval)planeLimit).TightSubtract(capDebit).Low;
            if (!(planeRoom > 0))
                return null;
            var (capTrim, planeLift) = ProjectSectionToPlane(plane, guide, planeRoom, planeDomain);
            var planeBound = ((Interval)planeLift).TightAdd(capDebit).High;
            var cylinderTrim = new BSplineCurve(1, [ReadUv(axialWindow.Min), ReadUv(axialWindow.Max)], [0, 0, 1, 1]);
            if (!CurveGapQueries.TryBoundLiftGapInDomain(guide, cylinderTrim, represented, cylinderDomain, clock,
                    tolerance / 16, cancellationToken, out var cylinderBound) || !(planeBound <= planeLimit))
                return null;
            var section = cylinderFirst
                ? new SplineSurfaceIntersectionCurve(guide, cylinderTrim, capTrim, cylinderBound, planeBound, SplineSectionKind.Tangent)
                : new SplineSurfaceIntersectionCurve(guide, capTrim, cylinderTrim, planeBound, cylinderBound, SplineSectionKind.Tangent);
            return new(section, signedInset, carrier);

            bool AgreesWithGenerator(Point3d point)
            {
                // Both ends of the affine ruling must agree with the actual
                // tangent generator, not only the point found on the middle ring.
                var relative = new RoundedVector3d(point) - axisOrigin;
                var radialPoint = relative - axisR * relative.Dot(axisR);
                return (radialPoint - radialR * cylinder.Radius).ScaledLength().High <= clockReach;
            }

            Point3d ReadUv(double height) => angularU ? new(station, height, 0) : new(height, station, 0);

            Interval InsetAt(Point3d point)
            {
                var relative = new RoundedVector3d(point) - axisOrigin;
                var axisPoint = axisOrigin + axisR * relative.Dot(axisR);
                var distance = (panelOrigin - axisPoint).Dot(normalR);
                return ((Interval)cylinder.Radius).TightMultiply(radialScale).TightSubtract(distance);
            }
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return null;
        }

        static (double Start, double End) HoldBoundary(ParameterInterval bounds, double start, double end, double roundoff)
        {
            var held = bounds.Clamp(start);
            if ((held == bounds.Min || held == bounds.Max) &&
                ((Interval)start).TightSubtract(held).Magnitude <= roundoff &&
                ((Interval)end).TightSubtract(held).Magnitude <= roundoff)
                return (held, held);
            return (start, end);
        }
    }
}
