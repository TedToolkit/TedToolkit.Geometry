// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the face-pair dispatch in solidcore/src/surface/procedural_sweep/cylinder_section.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal static SplineSurfaceIntersection? TryIntersectScrewCylinderFaces(BrepFace wall, BrepFace cylinder,
        Bounds2d cylinderDomain, bool wallFirst, double tolerance, CancellationToken cancellationToken)
    {
        if (wall.ScrewSweepDefinition is not { } sweep || !ReferenceEquals(wall.Surface, sweep.NurbsForm) ||
            cylinder.SurfaceLabel is not CylinderFaceLabel { Radius: > 0 and < double.PositiveInfinity } label ||
            cylinder.ProceduralBlend is not null || cylinder.ProceduralSweep is not null)
            return null;

        var zone = tolerance / 4;
        var fitZone = Math.Min(zone / 4, 1000);
        if (!(fitZone > 0))
            return null;

        try
        {
            if (ReadCylinderChart(cylinder.Surface) is not { } chart ||
                (chart.Swapped ? cylinderDomain.V : cylinderDomain.U) != chart.Domain.U ||
                !TryReadSectionCylinder(chart.Surface, chart.Swapped ? cylinderDomain.U : cylinderDomain.V,
                    label, zone, out var support, out var heights) ||
                !sweep.TryIntersectScrewCylinder(support, heights, zone, out var sections) || sections.IsEmpty)
                return null;

            var curves = new List<SplineSurfaceIntersectionCurve>(sections.Length);
            foreach (var section in sections)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var curve = section.Curve;
                var range = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
                if (!SurfaceParameterCurves.TryFit(cylinder.Surface, new SurfaceBoundaryEdge(curve, range),
                        out var fitted, fitZone, cylinderDomain) || fitted is not ICurve3d spatialTrim)
                    return null;
                var parameterSpline = BrepCurveGeometry.ReadExactAffineSpline(spatialTrim, range);
                if (parameterSpline is null || !TryPlaceCylinderTrim(parameterSpline, cylinderDomain, chart.Swapped, out var cylinderTrim))
                    return null;

                var wallTrim = BrepCurveGeometry.ToBoundedSpline(section.FaceParameters, range, 0);
                var atWall = wallTrim.Evaluate(range.Midpoint);
                var atCylinder = cylinderTrim.Evaluate(range.Midpoint);
                var (_, wu, wv) = wall.Surface.EvaluateWithDerivatives(atWall.X, atWall.Y);
                var (_, cu, cv) = cylinder.Surface.EvaluateWithDerivatives(atCylinder.X, atCylinder.Y);
                var alongSection = wu.Cross(wv).Cross(cu.Cross(cv)).Dot(curve.EvaluateWithDerivative(range.Midpoint).Derivative);
                if (!(Math.Abs(alongSection) > 0 && double.IsFinite(alongSection)))
                    return null;
                if ((alongSection > 0) != wallFirst)
                    (curve, wallTrim, cylinderTrim) = (curve.Reverse(), wallTrim.Reverse(), cylinderTrim.Reverse());
                if (!curve.TryBoundLiftGap(cylinderTrim, cylinder.Surface, out var gap, range, resolution: zone / 8,
                        sufficientBound: zone, cancellationToken: cancellationToken) || gap > zone)
                    return null;
                curves.Add(wallFirst
                    ? new(curve, wallTrim, cylinderTrim, 0, gap, SplineSectionKind.Crossing)
                    : new(curve, cylinderTrim, wallTrim, gap, 0, SplineSectionKind.Crossing));
            }
            return new(curves.ToArray(), [], [], [], null);
        }
        catch (ArithmeticException)
        {
            return null;
        }
    }

    internal static bool IsNaturalCylinderSectionChart(BSplineSurface form, CylinderFaceLabel label, double tolerance) =>
        ReadCylinderChart(form) is { Swapped: false } chart &&
        TryReadSectionCylinder(chart.Surface, chart.Domain.V, label, tolerance, out _, out _);

    private static bool TryReadSectionCylinder(BSplineSurface chart, ParameterInterval axial, CylinderFaceLabel label, double zone,
        [System.Diagnostics.CodeAnalysis.NotNullWhen(true)] out CylinderSurface3d? cylinder, out ParameterInterval heights)
    {
        cylinder = null;
        heights = default;
        var a = chart.ActiveSurfaceBounds.U;
        var axis = label.Frame.ZAxis;
        var origin = label.Frame.Origin;
        var points = chart.ControlPoints;
        var step = points[1].OffsetFrom(points[0]);
        var translation = axis.Scale(step.Dot(axis));
        if (!(translation.Length > 0 && translation.IsFinite))
            return false;

        for (var i = 0; i < points.Length; i += 2)
        {
            var scale = Math.Max(points[i].MaximumMagnitude, points[i + 1].MaximumMagnitude);
            var gap = points[i + 1].OffsetFrom(points[i]).Subtract(translation).Length;
            if (!(gap <= Math.Min(zone / 8, CertifiedGeometry.Gamma(32) * scale)))
                return false;
        }
        var ring = chart.CreateIsoCurveAtV(axial.Midpoint);
        var anchor = ring.Evaluate(a.Min);
        var center = origin.Along(axis, anchor.OffsetFrom(origin).Dot(axis));
        if (!Frame3d.TryCreateFromStep(center, axis, anchor.OffsetFrom(center), out var ringFrame) ||
            ConicSectionForm.FromSpline(new Circle3d(ringFrame, label.Radius), ring) is not { } conic ||
            conic.Angles.Length < Math.Tau - CertifiedGeometry.Gamma(128) * Math.Tau ||
            !Frame3d.TryReadOrthonormalAxes(origin, ringFrame.XAxis, ringFrame.YAxis, out var seamFrame))
            return false;

        var start = chart.Evaluate(a.Min, axial.Min).OffsetFrom(origin).Dot(axis);
        var end = chart.Evaluate(a.Min, axial.Max).OffsetFrom(origin).Dot(axis);
        heights = new(start, end);
        if (!(heights.Length > 0 && double.IsFinite(heights.Length)))
            return false;
        cylinder = new(seamFrame, label.Radius);
        return true;
    }

    private static bool TryPlaceCylinderTrim(BSplineCurve source, Bounds2d domain, bool angularV,
        [System.Diagnostics.CodeAnalysis.NotNullWhen(true)] out BSplineCurve? trim)
    {
        trim = null;
        var angular = angularV ? domain.V : domain.U;
        var middle = source.Evaluate(new ParameterInterval(source.DomainStart, source.DomainEnd).Midpoint);
        var period = Math.Floor(((angularV ? middle.Y : middle.X) - angular.Min) / angular.Length) * angular.Length;
        var margin = CertifiedGeometry.Gamma(128) * Math.Max(domain.U.MaximumMagnitude, domain.V.MaximumMagnitude);
        var controls = source.ControlPoints.ToArray();
        for (var i = 0; i < controls.Length; i++)
        {
            var p = controls[i];
            var uv = angularV ? new Point2d(p.X, p.Y - period) : new Point2d(p.X - period, p.Y);
            if (!domain.Contains(uv, margin))
                return false;
            var point = domain.Clamp(uv);
            controls[i] = new(point.X, point.Y, 0);
        }
        trim = new(source.Degree, controls, source.Knots, source.Weights);
        return true;
    }
}
