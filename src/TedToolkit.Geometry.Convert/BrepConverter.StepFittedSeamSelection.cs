// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts topology/edgeuse/p3.rs::pick_seam_curve for an authored U seam on a spline face.

namespace TedToolkit.Geometry.Convert;

public static partial class BrepConverter
{
    private static bool TrySelectStepSeamCopies(BSplineSurface support, PeriodicSplineSurface3d periodic,
        SurfaceBoundaryEdge firstUse, BSplineCurve2d lower, BSplineCurve2d upper, out bool firstIsLower)
    {
        firstIsLower = false;
        const double fraction = .48765;
        var jet = firstUse.Curve.EvaluateJet(firstUse.Interval.Evaluate(fraction), SplineKnotSide.Right);
        if (!new SurfaceProjector(periodic).TryProject(jet.Position, out var foot) ||
            !jet.FirstDerivative.TryNormalizeDirection(out var tangent))
            return false;

        var (_, du, dv) = support.EvaluateWithDerivatives(foot.Parameters.X, foot.Parameters.Y);
        if (!du.Cross(dv).Cross(tangent).TryNormalizeDirection(out var binormal))
            return false;

        var (lowerU, lowerV) = ReadTangents(lower);
        var (upperU, upperV) = ReadTangents(upper);
        if (!lowerU.TryNormalizeDirection(out var au) || !upperU.TryNormalizeDirection(out var bu) ||
            !lowerV.TryNormalizeDirection(out var av) || !upperV.TryNormalizeDirection(out var bv))
            return false;

        var lowTangency = av.AngleTo(tangent);
        var highTangency = bv.AngleTo(tangent);
        if (Math.Min(Math.Min(lowTangency, Math.PI - lowTangency), Math.Min(highTangency, Math.PI - highTangency)) >= Math.PI / 90)
            return false;

        var forwardLow = SelectLower(binormal);
        if (forwardLow == SelectLower(binormal.Scale(-1)))
            return false;
        firstIsLower = firstUse.IsReversed ? !forwardLow : forwardLow;
        return true;

        bool SelectLower(Vector3d direction)
        {
            var first = au.AngleTo(direction);
            var second = bu.AngleTo(direction);
            return Math.PI - Math.Max(first, second) > Math.Min(first, second);
        }

        (Vector3d U, Vector3d V) ReadTangents(BSplineCurve2d curve)
        {
            var interval = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
            var uv = curve.Evaluate(interval.Evaluate(fraction));
            var bounds = support.ActiveSurfaceBounds;
            var (_, u, v) = support.EvaluateWithDerivatives(bounds.U.Clamp(uv.X), bounds.V.Clamp(uv.Y));
            return (u, v);
        }
    }
}
