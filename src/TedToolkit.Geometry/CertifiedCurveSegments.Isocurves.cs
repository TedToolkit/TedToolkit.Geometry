// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Uses rounded tensor-product controls to bound SolidCore's implicit curve/iso_curve.rs representation.

namespace TedToolkit.Geometry;

internal static partial class CertifiedCurveSegments
{
    internal static bool TryReadIsocurve(SurfaceIsoCurve3d iso, ParameterInterval range, out List<RoundedSplineControl[]> nets)
    {
        nets = [];
        var surface = iso.Surface;
        var fixedU = iso.FixedAxis == SurfaceParameterAxis.U;
        var controls = CertifiedSplinePieceBounds.ReadControls(surface.ControlPoints, surface.Weights, out var coordinateScale);
        if (!SurfaceCertification.TryReadIsoControls(surface, controls, fixedU, iso.FixedParameter, iso.FixedSide, out var line))
            return false;

        // Restore world coordinates while the fixed-parameter section is still an outward enclosure.
        for (var i = 0; i < line.Length; i++)
        {
            var control = line[i];
            line[i] = new(control.X.TightMultiply(coordinateScale), control.Y.TightMultiply(coordinateScale),
                control.Z.TightMultiply(coordinateScale), surface.Weights.IsEmpty ? 1 : control.Weight);
        }
        var knots = fixedU ? surface.KnotsV : surface.KnotsU;
        var degree = fixedU ? surface.DegreeV : surface.DegreeU;
        return AppendSpline(line, knots, degree, range, 0, nets, SplineKnotSide.Right);
    }
}
