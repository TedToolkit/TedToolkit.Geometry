// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts topology/trimming_tools.rs::is_loop_uv_gap_within_tolerance.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public static partial class SurfaceCertification
{
    internal static bool ClearsLoopGap(BSplineSurface support, Bounds2d gap, Point3d first, Point3d last, double tolerance)
    {
        var ku = support.KnotsU;
        var kv = support.KnotsV;
        var pu = support.DegreeU;
        var pv = support.DegreeV;
        var controls = CertifiedSplinePieceBounds.ReadControls(support.ControlPoints, support.Weights, out var scale);
        if (gap.Width == 0 || gap.Height == 0)
        {
            var fixedU = gap.Width == 0;
            var knots = fixedU ? kv : ku;
            var domain = fixedU ? gap.V : gap.U;
            var degree = fixedU ? pv : pu;
            if (!CertifiedSplinePieceBounds.CanClip(knots, degree, domain) ||
                !TryReadIsoControls(support, controls, fixedU, fixedU ? gap.Min.X : gap.Min.Y,
                    SplineKnotSide.Right, out var line))
                return false;
            controls = CertifiedSplinePieceBounds.Clip(line, knots, degree, 1, domain);
        }
        else
        {
            if (!CertifiedSplinePieceBounds.CanClip(ku, pu, gap.U) || !CertifiedSplinePieceBounds.CanClip(kv, pv, gap.V))
                return false;
            controls = CertifiedSplinePieceBounds.ClipSurface(controls, ku, kv, pu, pv, gap);
        }

        var a = new RoundedVector3d(first);
        var b = new RoundedVector3d(last);
        foreach (var c in controls)
        {
            if (!(c.Weight.Low > 0 && c.Weight.IsFinite))
                return false;
            var point = new RoundedVector3d(Read(c.X), Read(c.Y), Read(c.Z));
            if (!point.IsFinite || !((point - a).Length().High <= tolerance && (point - b).Length().High <= tolerance))
                return false;

            Interval Read(Interval x) => x.TightDivide(c.Weight).TightMultiply(scale);
        }
        return controls.Length != 0;
    }

    internal static bool TryReadIsoControls(BSplineSurface support, RoundedSplineControl[] controls, bool fixedU,
        double value, SplineKnotSide side, out RoundedSplineControl[] line)
    {
        var knots = fixedU ? support.KnotsU : support.KnotsV;
        var degree = fixedU ? support.DegreeU : support.DegreeV;
        var basis = new Interval[degree + 1];
        var span = SplineBasis.FindSpan(knots, degree, value, side);
        line = [];
        if (!TryReadBasis(knots, span, value, basis, [], out var first))
            return false;
        var columns = support.KnotsV.Length - support.DegreeV - 1;
        line = new RoundedSplineControl[fixedU ? columns : controls.Length / columns];
        for (var i = 0; i < line.Length; i++)
            for (var j = 0; j < basis.Length; j++)
            {
                var index = fixedU ? (first + j) * columns + i : i * columns + first + j;
                line[i] = RoundedSplineControl.Add(line[i], RoundedSplineControl.Scale(controls[index], basis[j]));
            }
        return true;
    }
}
