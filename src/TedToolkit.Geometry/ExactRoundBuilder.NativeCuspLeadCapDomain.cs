// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the constant-radius tangent End's original cap continuation in
// blend/fillet_corner/topology/nx1_end.rs and surface/extend/analytic.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    // The corner has already chosen extension of this tangent End face.
    // The closed angular direction stays fixed. Along each degree-one ruling
    // the Natural continuation is the same affine span, which supplies the
    // two parameter bounds at the requested physical distance.
    internal static bool TryContinueNativeCuspLeadCap(BrepFace cap, double radius,
        [NotNullWhen(true)] out BrepFace? extended)
    {
        extended = null;
        if (!(double.IsFinite(radius) && radius > 0) ||
            cap.SurfaceLabel is not CylinderFaceLabel cylinder ||
            cap.ProceduralBlend is not null || cap.ProceduralSweep is not null || cap.DraftedSurface is not null)
            return false;
        var form = cap.Surface;
        var alongU = form.DegreeU == 1 && form.ControlPointCountU == 2 && form.IsClosed(SurfaceParameterAxis.V);
        var alongV = form.DegreeV == 1 && form.ControlPointCountV == 2 && form.IsClosed(SurfaceParameterAxis.U);
        if (alongU == alongV || !form.LiesOnAnalyticSupport(new CylinderSurface3d(cylinder.Frame, cylinder.Radius)))
            return false;

        var original = form.ActiveSurfaceBounds;
        var center = original.Midpoint;
        var (_, du, dv) = form.EvaluateWithDerivatives(center.X, center.Y);
        var direction = alongU ? du : dv;
        if (!direction.TryGetLengthAndDirection(out var speed, out var unit) ||
            unit.Cross(cylinder.Frame.ZAxis).Length > AngularRoundoff)
            return false;
        var distance = 7.5 * radius;
        var width = distance / speed;
        var axial = alongU ? original.U : original.V;
        if (!(double.IsFinite(width) && axial.Min - width < axial.Min && axial.Max + width > axial.Max))
            return false;
        var axis = alongU ? SurfaceParameterAxis.U : SurfaceParameterAxis.V;
        var next = form.ContinueEndpointSpanTo(axial.Min - width, axis).ContinueEndpointSpanTo(axial.Max + width, axis);
        if (!next.LiesOnAnalyticSupport(new CylinderSurface3d(cylinder.Frame, cylinder.Radius)))
            return false;
        extended = new BrepFace(next, cap.Loops.ToArray(), cap.FirstSideIsReversed,
            cap.MassAttribute, next.ActiveSurfaceBounds, cap.SurfaceLabel).WithTolerance(cap.Tolerance);
        return true;
    }
}
