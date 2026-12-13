// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Circular sections on the two offset cylinders in blend/fillet_section/definition.rs.

namespace TedToolkit.Geometry;

internal sealed record CrossBoreFilletSurface(BSplineSurface Skin, BSplineCurve StockUv, BSplineCurve BoreUv, double Bound)
{
    // A full closed near rim of a centered, transverse cylindrical bore. The two seams
    // begin on the same ruling direction. The bore's increasing angle points toward the
    // positive stock axis, and the hole selected here faces the bore's negative axis.
    internal static CrossBoreFilletSurface? Create(BrepFace stock, BrepFace bore, double fillet, double tolerance,
        CancellationToken token)
    {
        if (stock.SurfaceLabel is not CylinderFaceLabel a || bore.SurfaceLabel is not CylinderFaceLabel b ||
            !(fillet > tolerance && tolerance > 0)) return null;
        var level = a.Frame.ToLocal(b.Frame.Origin);
        var r = b.Radius + fillet;
        var s = a.Radius - fillet;
        if (!(s > 0 && r <= .5 * s)) return null;
        var stockRange = stock.Surface.ActiveSurfaceBounds;
        var boreRange = bore.Surface.ActiveSurfaceBounds;
        if (level.Z - r <= stockRange.V.Min || level.Z + r >= stockRange.V.Max ||
            level.Y - s <= boreRange.V.Min || level.Y - Math.Sqrt(s * s - r * r) >= boreRange.V.Max)
            return null;
        var stockChart = SurfaceOfRevolution3d.CreateCylinder(a.Frame, a.Radius, stockRange.V);
        var boreChart = SurfaceOfRevolution3d.CreateCylinder(b.Frame, b.Radius, boreRange.V);
        if (stockChart.SplineDomain != stockRange || boreChart.SplineDomain != boreRange ||
            !stock.Surface.LiesOnAnalyticSupport(new CylinderSurface3d(a.Frame, a.Radius)) ||
            !bore.Surface.LiesOnAnalyticSupport(new CylinderSurface3d(b.Frame, b.Radius))) return null;

        // At each angle the transverse circle is an exact positive-weight quadratic.
        // Interpolate its homogeneous controls at Chebyshev-Lobatto nodes in angle.
        // In the complex strip |Im(theta)| <= .5, |cos|, |sin| <= cosh(.5). Thus
        // |r*cos/s| < .57 and |(r/s)*cos^2| < .64. Both square roots and the middle
        // control's division by 1-(r/s)*cos^2 are regular throughout a radius-.5 disk.
        // 16*R bounds each local homogeneous coordinate there, 2 bounds each weight.
        // The degree-seven Lobatto nodal product is at most h^8/2^14. Cauchy's
        // derivative bound and the positive section denominator give this spatial limit.
        const int degree = 7;
        var spans = 16;
        var roundoff = 4096 * 2.220446049250313e-16 *
            (a.Radius + Math.Abs(level.Z) + a.Frame.Origin.OffsetFrom(new(0, 0, 0)).Length);
        var axisError = a.Frame.XAxis.Subtract(b.Frame.XAxis).Length + a.Frame.ZAxis.Subtract(b.Frame.YAxis).Length;
        var placement = Math.Abs(level.X) + (a.Radius + level.OffsetFrom(new(0, 0, 0)).Length + r) * axisError;
        // The circular construction uses the nominal perpendicular, centered chart. Admit only
        // placement discrepancies at arithmetic roundoff and reserve them in the published bound.
        if (!(64 * placement <= roundoff)) return null;
        roundoff += 64 * placement;
        double bound;
        do
        {
            bound = 128 * a.Radius * Math.Pow(2 * Math.Tau / spans, 8) / 16384 + roundoff;
            if (bound <= tolerance / 4) break;
            spans *= 2;
        } while (spans <= 128);
        if (spans > 128) return null;
        var sites = Enumerable.Range(0, degree + 1).Select(i => (1 - Math.Cos(i * Math.PI / degree)) / 2).ToArray();
        var rows = spans * degree + 1;
        var net = new Point3d[rows * 3];
        var weights = new double[net.Length];
        var auv = new Point3d[rows];
        var buv = new Point3d[rows];
        var knots = new List<double>(rows + degree + 1) { 0 };
        var points = new Point3d[6][];
        for (var i = 0; i < points.Length; ++i) points[i] = new Point3d[degree + 1];
        for (var span = 0; span < spans; ++span)
        {
            token.ThrowIfCancellationRequested();
            for (var j = 0; j <= degree; ++j)
            {
                double phase = (span + sites[j]) / spans;
                var (sn, cs) = phase == 1 || phase == 0 ? (0d, 1d) : Math.SinCos(Math.Tau * phase);
                var x = r * cs;
                var y = Math.Sqrt((s - x) * (s + x));
                var z = r * sn;
                var center = new Point3d(x, y, z);
                var na = new Vector3d(x / s, y / s, 0);
                var nb = new Vector3d(-cs, 0, -sn);
                var d = 1 + na.Dot(nb);
                var w = Math.Sqrt(d / 2);
                var pa = center.Along(na, fillet);
                var pb = center.Along(nb, fillet);
                var middle = center.Along(na.Add(nb), fillet / d);
                points[0][j] = pa;
                points[1][j] = new(middle.X * w, middle.Y * w, middle.Z * w);
                points[2][j] = pb;
                points[3][j] = new(w, 0, 0);
                var uv = stockChart.ConvertStepToSpline(Math.Atan2(pa.Y, pa.X) * (180 / Math.PI), pa.Z + level.Z);
                var st = boreChart.ConvertStepToSpline(phase * 360, level.Y - pb.Y);
                points[4][j] = new(uv.X, uv.Y, 0);
                points[5][j] = new(st.X, st.Y, 0);
            }
            var fit = Array.ConvertAll(points, p => BSplineCurve.Interpolate(p, sites, degree));
            for (var j = span == 0 ? 0 : 1; j <= degree; ++j)
            {
                var row = span * degree + j;
                var w = fit[3].ControlPoints[j].X;
                if (!(w > .45 && w <= 1.01)) return null;
                for (var k = 0; k < 3; k++)
                {
                    var p = fit[k].ControlPoints[j];
                    var weight = k == 1 ? w : 1;
                    var world = a.Frame.ToWorld(new Point3d(p.X / weight, p.Y / weight, level.Z + p.Z / weight));
                    net[row * 3 + k] = world;
                    weights[row * 3 + k] = weight;
                }
                auv[row] = fit[4].ControlPoints[j];
                buv[row] = fit[5].ControlPoints[j];
            }
            for (var j = 0; j < degree; ++j) knots.Add(span);
        }
        for (var j = 0; j <= degree; ++j) knots.Add(spans);
        var ku = knots.ToArray();
        var skin = new BSplineSurface(degree, 2, net, ku, [0, 0, 0, 1, 1, 1], weights);
        var stockUv = new BSplineCurve(degree, auv, ku);
        var boreUv = new BSplineCurve(degree, buv, ku);
        if (!skin.CreateIsoCurveAtV(0).TryBoundLiftGap(stockUv, stock.Surface, out var errA,
                resolution: tolerance / 32, sufficientBound: tolerance / 2, cancellationToken: token) ||
            !skin.CreateIsoCurveAtV(1).TryBoundLiftGap(boreUv, bore.Surface, out var errB,
                resolution: tolerance / 32, sufficientBound: tolerance / 2, cancellationToken: token) ||
            Math.Max(errA, errB) > tolerance / 2) return null;
        return new(skin, stockUv, boreUv, Math.Max(bound, Math.Max(errA, errB)));
    }
}
