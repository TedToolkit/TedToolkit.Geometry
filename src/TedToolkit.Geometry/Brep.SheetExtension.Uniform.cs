// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts surface/extend/uniform.rs::distance_is_uniform, legs_square_to and
// surface/extend/sides.rs::round_the_axis. See also surface/surf_of_revolution/p1.rs::new.

using Exact = TedToolkit.Geometry.FloatingPointExpansion;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private static bool IsAnalyticSheetExtensionUniform(BrepFace face, SurfaceBoundarySides side,
        CertifiedSurfaceContinuation continuation)
    {
        if (face.Plane is not null)
            return true;
        if (face.SurfaceLabel is LinearExtrusionFaceLabel extrusion)
            return IsSquareSheetExtrusion(extrusion);
        if (face.SurfaceLabel is RevolutionFaceLabel turned)
            return continuation == CertifiedSurfaceContinuation.Natural &&
                IsPlanarSheetMeridian(face.Surface, turned.Revolution, side);

        // A zero-angle cone is a cylinder in the source. The cone evaluator
        // excludes this limit, so verify the cylindrical net directly.
        if (face.SurfaceLabel is ConeFaceLabel limit && Math.Abs(limit.HalfAngleRadians) < 1e-12)
        {
            var radius = limit.RadiusAtOrigin;
            return radius > 0 && double.IsFinite(radius) && Math.Abs(limit.HalfAngleRadians) * (180 / Math.PI) < 1e-12 &&
                face.NurbsForm.LiesOnAnalyticSupport(new CylinderSurface3d(limit.Frame, radius));
        }
        if (ReadAnalyticFootSupport(face) is not { } analytic ||
            ReadSheetAnalyticChart(face.Surface, analytic.Surface, analytic.Frame, face.Surface.ActiveSurfaceBounds) is not { } chart)
            return false;

        // Which coordinate grows, after undoing any exchange of the spline axes?
        var alongGenerator = chart.MapSide(side) is SurfaceBoundarySides.MinimumV or SurfaceBoundarySides.MaximumV;
        return analytic.Surface switch
        {
            CylinderSurface3d => true,
            ConeSurface3d => alongGenerator,
            SphereSurface3d or TorusSurface3d => alongGenerator && continuation == CertifiedSurfaceContinuation.Natural,
            _ => false,
        };
    }

    // Work on the generator, not the translated controls, whose sums can
    // round. Clear both weights before taking each exact dot product.
    private static bool IsSquareSheetExtrusion(LinearExtrusionFaceLabel label)
    {
        var extrusion = label.Extrusion;
        BSplineCurve profile;
        try
        {
            _ = extrusion.BuildMappedSplineForm(label.AnalyticDomain, label.SplineAxesSwapped, out profile, out _);
        }
        catch (Exception unsupported) when (unsupported is ArgumentException or NotSupportedException or ArithmeticException)
        {
            return false;
        }

        var controls = profile.ControlPoints;
        var weights = profile.Weights;
        var first = controls[0];
        var w0 = weights.IsEmpty ? 1 : weights[0];
        var step = extrusion.TranslationPerUnit;
        for (var i = 1; i < controls.Length; i++)
        {
            var p = controls[i];
            var w = weights.IsEmpty ? 1 : weights[i];
            double[] sum = [];
            if (!AddProduct(p.X, first.X, step.X) || !AddProduct(p.Y, first.Y, step.Y) ||
                !AddProduct(p.Z, first.Z, step.Z) || !Exact.IsZero(sum))
                return false;

            bool AddProduct(double current, double start, double component)
            {
                if (!Exact.TryProduct(w0, current * w, out var a) ||
                    !Exact.TryProduct(w, start * w0, out var b) ||
                    !Exact.TryScale(Exact.Subtract(a, b), component, out var term))
                    return false;
                sum = Exact.Add(sum, term);
                return true;
            }
        }
        return true;
    }

    private static bool IsPlanarSheetMeridian(BSplineSurface support, PlacedRevolutionSurface3d revolution,
        SurfaceBoundarySides side)
    {
        if (!revolution.Placement.TryGetFrame(out var frame))
            return false;
        var profile = revolution.Profile;
        var axis = revolution.UnitAxis;
        var origin = revolution.AxisOrigin;
        var domain = revolution.ProfileDomain;
        if (profile is Line3d)
            domain = revolution.ProfileParameterFirst ? support.ActiveSurfaceBounds.U : support.ActiveSurfaceBounds.V;
        if (!double.IsFinite(domain.Midpoint))
            return false;

        BSplineCurve? guide;
        try
        {
            guide = profile is Circle3d or Ellipse3d or CircularArc3d or EllipticalArc3d
                ? BrepCurveGeometry.ToBoundedSpline(profile, domain, 0)
                : BrepCurveGeometry.ReadExactAffineSpline(profile, domain);
        }
        catch (Exception unsupported) when (unsupported is ArgumentException or NotSupportedException or ArithmeticException)
        {
            return false;
        }
        if (guide is null)
            return false;
        var middle = profile.Evaluate(domain.Midpoint);
        var planeTolerance = 100 * 1e-12 * (1 + middle.MaximumMagnitude);
        Vector3d normal = default;
        foreach (var control in guide.ControlPoints)
        {
            var arm = control.OffsetFrom(origin);
            if (axis.Cross(arm).TryNormalizeDirection(out normal))
                break;
        }
        if (normal == default)
            return false;
        foreach (var control in guide.ControlPoints)
            if (!(Math.Abs(normal.Dot(control.OffsetFrom(origin))) <= planeTolerance))
                return false;

        // Chart transposition can retain the same revolution label. Classify
        // the actual azimuth derivative after applying the authored placement.
        var center = support.ActiveSurfaceBounds.Midpoint;
        var (p, u, v) = support.EvaluateWithDerivatives(center.X, center.Y);
        var axisPoint = frame.ToWorld(origin);
        var worldAxis = frame.ToWorld(axis);
        if (!worldAxis.Cross(p.OffsetFrom(axisPoint)).TryNormalizeDirection(out var azimuth) ||
            !u.TryNormalizeDirection(out var du) || !v.TryNormalizeDirection(out var dv))
            return false;
        var growsU = side is SurfaceBoundarySides.MinimumU or SurfaceBoundarySides.MaximumU;
        var generator = growsU ? du : dv;
        var parallel = growsU ? dv : du;
        return Math.Abs(azimuth.Dot(generator)) <= 1e-8 && Math.Abs(azimuth.Dot(parallel)) >= 1 - 1e-8;
    }
}
