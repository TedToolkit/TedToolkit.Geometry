// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the analytic coverage check in SolidCore's topology/edge.rs::is_topological.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private static (BSplineSurface Support, FaceChartMap SecondMap)? TryCoverCylinderChart(BrepFace first, BrepFace second,
        BrepTrim firstTrim, BrepTrim secondTrim, bool flip)
    {
        if (first.SurfaceLabel is not CylinderFaceLabel cylinder || second.SurfaceLabel is not CylinderFaceLabel ||
            ReadCylinderChart(first.NurbsForm) is not { } a || ReadCylinderChart(second.NurbsForm) is not { } b)
            return null;
        var support = new CylinderSurface3d(cylinder.Frame, cylinder.Radius);
        if (!a.Surface.LiesOnAnalyticSupport(support) || !b.Surface.LiesOnAnalyticSupport(support))
            return null;

        var ua = ReadMidpoint(firstTrim, a.Swapped);
        var ub = ReadMidpoint(secondTrim, b.Swapped);
        var (_, tangentA, _) = a.Surface.EvaluateWithDerivatives(ua.X, ua.Y);
        var (_, tangentB, _) = b.Surface.EvaluateWithDerivatives(ub.X, ub.Y);
        var reverseU = tangentA.Dot(tangentB) < 0;
        var axis = cylinder.Frame.ZAxis;
        var heightA = a.Surface.Evaluate(a.Domain.U.Min, a.Domain.V.Min);
        var heightB = b.Surface.Evaluate(b.Domain.U.Min, b.Domain.V.Min);
        var speedA = a.Surface.Evaluate(a.Domain.U.Min, a.Domain.V.Max).OffsetFrom(heightA).Dot(axis) / a.Domain.V.Length;
        var speedB = b.Surface.Evaluate(b.Domain.U.Min, b.Domain.V.Max).OffsetFrom(heightB).Dot(axis) / b.Domain.V.Length;
        var reverseV = (speedA < 0) != (speedB < 0);
        if (speedA == 0 || speedB == 0 || (a.Swapped ^ b.Swapped ^ reverseU ^ reverseV) != flip)
            return null;

        var period = a.Domain.Width;
        var fraction = (ub.X - b.Domain.U.Min) / b.Domain.Width;
        var from = ua.X - period * (reverseU ? 1 - fraction : fraction);
        var lowB = a.Domain.V.Min + heightB.OffsetFrom(heightA).Dot(axis) / speedA;
        var highB = lowB + b.Domain.V.Length * speedB / speedA;
        var map = new FaceChartMap(b.Domain, new(new ParameterInterval(from, from + period), new(lowB, highB)),
            b.Swapped, reverseU, reverseV, a.Swapped);

        // Equal circle geometry does not establish equal UV rates. Compare the exact
        // rational curves after rotating the first chart to the second chart's origin.
        var start = (from - a.Domain.U.Min) % period;
        if (start < 0)
            start += period;
        var ring = a.Surface.CreateIsoCurveAtV(a.Domain.V.Min);
        var ringB = b.Surface.CreateIsoCurveAtV(b.Domain.V.Min);
        if (reverseU)
            ringB = ringB.Reverse();
        var shift = axis.Scale(heightA.OffsetFrom(heightB).Dot(axis));
        var points = ringB.ControlPoints.ToArray();
        for (var i = 0; i < points.Length; i++)
            points[i] = points[i].Along(shift, 1);
        ringB = BSplineCurve.FromControlNet(ringB.Degree, points, ringB.Knots, ringB.Weights);
        var origin = FindRingKnot(ring, a.Domain.U.Min + start);
        if (origin > ring.DomainStart && origin < ring.DomainEnd)
        {
            try { ring = ring.MoveSeam(origin); }
            catch (InvalidOperationException) { return null; }
        }
        if (!SameIsoSpline(ring, ringB))
            return null;

        var axial = new ParameterInterval(Math.Min(a.Domain.V.Min, Math.Min(lowB, highB)), Math.Max(a.Domain.V.Max, Math.Max(lowB, highB)));
        var natural = a.Surface;
        if (axial != a.Domain.V)
        {
            var net = a.Surface.ControlPoints.ToArray();
            for (var i = 0; i < net.Length; i += 2)
            {
                var basePoint = net[i];
                var span = net[i + 1].OffsetFrom(basePoint);
                net[i] = basePoint.Along(span, (axial.Min - a.Domain.V.Min) / a.Domain.V.Length);
                net[i + 1] = basePoint.Along(span, (axial.Max - a.Domain.V.Min) / a.Domain.V.Length);
            }
            natural = new(a.Surface.DegreeU, 1, net, a.Surface.KnotsU, [axial.Min, axial.Min, axial.Max, axial.Max], a.Surface.Weights);
        }
        return (a.Swapped ? natural.SwapUV() : natural, map);

        static Point2d ReadMidpoint(BrepTrim trim, bool swap)
        {
            var curve = trim.ParameterCurve;
            var point = curve.Evaluate(double.Lerp(curve.DomainStart, curve.DomainEnd, .5));
            return swap ? new(point.Y, point.X) : new(point.X, point.Y);
        }

        static double FindRingKnot(BSplineCurve ring, double start)
        {
            foreach (var knot in ring.Knots)
                if (Math.Abs(start - knot) <= 4e-14 * (ring.DomainEnd - ring.DomainStart))
                    return knot;
            return start;
        }
    }

    private static (BSplineSurface Surface, Bounds2d Domain, bool Swapped)? ReadCylinderChart(BSplineSurface form)
    {
        var swapped = form.DegreeU == 1 && form.ControlPointCountU == 2;
        var surface = swapped ? form.SwapUV() : form;
        if (surface.DegreeU != 2 || surface.DegreeV != 1 || surface.ControlPointCountV != 2 || surface.Weights.IsEmpty ||
            !surface.IsPeriodic(SurfaceParameterAxis.U))
            return null;
        for (var i = 0; i < surface.Weights.Length; i += 2)
            if (surface.Weights[i] != surface.Weights[i + 1])
                return null;
        return (surface, surface.ActiveSurfaceBounds, swapped);
    }
}
