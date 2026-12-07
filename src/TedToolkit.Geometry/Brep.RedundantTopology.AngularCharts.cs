// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts same-support chart coverage and seam retention in topology/edge.rs and topology/face/p1.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private readonly record struct FaceChartMap(Bounds2d Source, Bounds2d Target, bool SwapInput, bool ReverseU,
        bool ReverseV, bool SwapOutput = false)
    {
        internal double? ProjectiveRateU { get; init; }
        internal double? ProjectiveRateV { get; init; }
        internal bool IsProjective => ProjectiveRateU.HasValue || ProjectiveRateV.HasValue;

        internal Point3d Map(Point3d control)
        {
            var (u, v) = SwapInput ? (control.Y, control.X) : (control.X, control.Y);
            var mappedU = MapAxis(u, Source.U, Target.U, ReverseU, ProjectiveRateU);
            var mappedV = MapAxis(v, Source.V, Target.V, ReverseV, ProjectiveRateV);
            return SwapOutput ? new(mappedV, mappedU, 0) : new(mappedU, mappedV, 0);
        }

        private static double MapAxis(double value, ParameterInterval source, ParameterInterval target, bool reverse, double? rate)
        {
            var fraction = (value - source.Min) / source.Length;
            var oriented = reverse ? 1 - fraction : fraction;
            return rate.HasValue ? SurfaceCoverMap.MapAxis(oriented, target, rate) : double.Lerp(target.Min, target.Max, oriented);
        }
    }

    private static BrepLoop MapLoopToFaceChart(BrepLoop loop, FaceChartMap map, CancellationToken cancellationToken)
    {
        if (loop.Vertex.HasValue)
            return loop;
        var trims = new BrepTrim[loop.TrimCount];
        for (var i = 0; i < trims.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var trim = loop.GetTrim(i);
            var source = trim.ParameterCurve;
            var interval = new ParameterInterval(source.DomainStart, source.DomainEnd);
            if (map.IsProjective)
            {
                var exact = BrepCurveGeometry.ReadExactAffineSpline(source, interval)?.Reparameterize(interval) ??
                    throw new ArithmeticException("The original trim does not supply an exact spline parameterization.");
                trims[i] = trim with { ParameterCurve = MapProjectiveTrim(exact, map, cancellationToken) };
                continue;
            }
            var curve = BrepCurveGeometry.ToBoundedSpline(source, interval, 0);
            var points = new Point3d[curve.ControlPoints.Length];
            for (var j = 0; j < points.Length; j++)
                points[j] = map.Map(curve.ControlPoints[j]);
            trims[i] = trim with { ParameterCurve = BSplineCurve.FromControlNet(curve.Degree, points, curve.Knots, curve.Weights) };
        }
        return new(trims);
    }

    private static FaceChartMap? TryAlignFaceCharts(BSplineSurface first, BSplineSurface second, bool flip)
    {
        // An axis permutation or reflection changes the order of otherwise identical controls.
        for (var variant = 0; variant < 8; variant++)
        {
            var swap = (variant & 1) != 0;
            var reverseU = (variant & 2) != 0;
            var reverseV = (variant & 4) != 0;
            if ((swap ^ reverseU ^ reverseV) != flip)
                continue;
            var adjusted = swap ? second.SwapUV() : second;
            var source = adjusted.ActiveSurfaceBounds;
            if (adjusted.DegreeU != first.DegreeU || adjusted.DegreeV != first.DegreeV ||
                adjusted.ControlPointCountU != first.ControlPointCountU || adjusted.ControlPointCountV != first.ControlPointCountV)
                continue;
            if (reverseU)
                adjusted = adjusted.ReverseU();
            if (reverseV)
                adjusted = adjusted.ReverseV();
            if (adjusted.ControlPoints.SequenceEqual(first.ControlPoints) && adjusted.Weights.SequenceEqual(first.Weights) &&
                SameNormalizedKnots(first.KnotsU, first.ActiveSurfaceBounds.U, adjusted.KnotsU, adjusted.ActiveSurfaceBounds.U) &&
                SameNormalizedKnots(first.KnotsV, first.ActiveSurfaceBounds.V, adjusted.KnotsV, adjusted.ActiveSurfaceBounds.V))
                return new(source, first.ActiveSurfaceBounds, swap, reverseU, reverseV);
        }
        return null;

        static bool SameNormalizedKnots(ReadOnlySpan<double> a, ParameterInterval da, ReadOnlySpan<double> b, ParameterInterval db)
        {
            if (a.Length != b.Length)
                return false;
            for (var i = 0; i < a.Length; i++)
                if (Math.Abs((a[i] - da.Min) / da.Length - (b[i] - db.Min) / db.Length) > 4e-14)
                    return false;
            return true;
        }
    }

    private static bool IsNaturalFaceSeam(BSplineSurface surface, BrepTrim trim)
    {
        var domain = surface.ActiveSurfaceBounds;
        var tolerance = FaceUvRegion.ReadResolution(domain);
        var curve = trim.ParameterCurve;
        var first = curve.Evaluate(curve.DomainStart);
        var last = curve.Evaluate(curve.DomainEnd);
        return OnSeam(domain.U, first.X, last.X, SurfaceParameterAxis.U) || OnSeam(domain.V, first.Y, last.Y, SurfaceParameterAxis.V);

        bool OnSeam(ParameterInterval interval, double start, double end, SurfaceParameterAxis axis)
        {
            var seam = Math.Abs(start - interval.Min) <= tolerance ? interval.Min : interval.Max;
            if (Math.Abs(start - seam) > tolerance || Math.Abs(end - seam) > tolerance || !surface.IsClosed(axis))
                return false;
            var spline = BrepCurveGeometry.ToBoundedSpline(curve, new(curve.DomainStart, curve.DomainEnd), 0);
            foreach (var control in spline.ControlPoints)
                if (Math.Abs((axis == SurfaceParameterAxis.U ? control.X : control.Y) - seam) > tolerance)
                    return false;
            return true;
        }
    }

    private readonly record struct AngularStrip(BSplineSurface Surface, Bounds2d Domain, bool Swap, bool AtMinimum)
    {
        internal Point3d Contact(bool high) => Surface.Evaluate(AtMinimum ? Domain.U.Min : Domain.U.Max,
            high ? Domain.V.Max : Domain.V.Min);
    }

    private (BSplineSurface Support, FaceChartMap SecondMap)? TryJoinAngularFaces(BrepFace first, BrepFace second,
        BrepTrim firstMeridian, BrepTrim secondMeridian, bool flip)
    {
        if (first.SurfaceLabel is not (null or CylinderFaceLabel or ConeFaceLabel) ||
            second.SurfaceLabel is not (null or CylinderFaceLabel or ConeFaceLabel) ||
            ReadAngularStrip(first, firstMeridian) is not { } a || ReadAngularStrip(second, secondMeridian) is not { } b)
            return null;
        var support = a.Surface.RecognizeAnalyticSupport(0);
        if (support is not (CylinderSurface3d or ConeSurface3d) || !b.Surface.LiesOnAnalyticSupport(support))
            return null;

        var tolerance = Tolerance * .01;
        var reverseU = a.AtMinimum == b.AtMinimum;
        var reverseV = a.Contact(false).OffsetFrom(b.Contact(false)).Length > tolerance;
        if ((a.Swap ^ b.Swap ^ reverseU ^ reverseV) != flip ||
            a.Contact(false).OffsetFrom(b.Contact(reverseV)).Length > tolerance ||
            a.Contact(true).OffsetFrom(b.Contact(!reverseV)).Length > tolerance)
            return null;

        var secondChart = b.Surface;
        if (reverseU)
            secondChart = secondChart.ReverseU();
        if (reverseV)
            secondChart = secondChart.ReverseV();
        var targetU = a.AtMinimum
            ? new ParameterInterval(a.Domain.U.Min - b.Domain.Width, a.Domain.U.Min)
            : new ParameterInterval(a.Domain.U.Max, a.Domain.U.Max + b.Domain.Width);
        var target = new Bounds2d(targetU, a.Domain.V);
        secondChart = secondChart.Reparameterize(target);

        var (lo, hi) = (a.Domain.V.Min, a.Domain.V.Max);
        var lowA = a.Surface.CreateIsoCurveAtV(lo);
        var lowB = secondChart.CreateIsoCurveAtV(lo);
        var frame = support is CylinderSurface3d cylinder ? cylinder.Frame : ((ConeSurface3d)support).Frame;
        if (!TryMeasureAngularTraversal(lowA, frame, out var sweepA) || !TryMeasureAngularTraversal(lowB, frame, out var sweepB) ||
            Math.Sign(sweepA) != Math.Sign(sweepB) || Math.Abs(sweepA + sweepB) > Math.Tau + 1e-10)
            return null;

        var highA = a.Surface.CreateIsoCurveAtV(hi);
        var highB = secondChart.CreateIsoCurveAtV(hi);
        if (JoinRows(lowA, lowB) is not { } lower || JoinRows(highA, highB) is not { } upper ||
            lower.Degree != upper.Degree || !lower.Knots.SequenceEqual(upper.Knots) || !lower.Weights.SequenceEqual(upper.Weights))
            return null;
        var controls = new Point3d[2 * lower.ControlPoints.Length];
        var weights = new double[controls.Length];
        for (var i = 0; i < lower.ControlPoints.Length; i++)
        {
            controls[2 * i] = lower.ControlPoints[i];
            controls[2 * i + 1] = upper.ControlPoints[i];
            weights[2 * i] = weights[2 * i + 1] = lower.Weights[i];
        }
        var combined = new BSplineSurface(lower.Degree, 1, controls, lower.Knots, [lo, lo, hi, hi], weights);
        if (Math.Abs(Math.Abs(sweepA + sweepB) - Math.Tau) <= 1e-10 && !combined.IsPeriodic(SurfaceParameterAxis.U))
            return null;

        return (a.Swap ? combined.SwapUV() : combined, new(b.Domain, target, b.Swap, reverseU, reverseV, a.Swap));

        BSplineCurve? JoinRows(BSplineCurve aRow, BSplineCurve bRow) => a.AtMinimum
            ? BSplineCurve.Join([new(bRow), new(aRow)])
            : BSplineCurve.Join([new(aRow), new(bRow)]);
    }

    private AngularStrip? ReadAngularStrip(BrepFace face, BrepTrim shared)
    {
        if (shared.Edge is not { } edge || !IsAffineBooleanEdge(GetEdge(edge).Curve))
            return null;
        var basis = face.Surface;
        var swap = basis.DegreeU == 1 && basis.ControlPointCountU == 2 && basis.DegreeV >= 2;
        var surface = swap ? basis.SwapUV() : basis;
        if (surface.DegreeV != 1 || surface.ControlPointCountV != 2 || surface.DegreeU < 2 || surface.Weights.IsEmpty)
            return null;
        for (var i = 0; i < surface.Weights.Length; i += 2)
            if (surface.Weights[i] != surface.Weights[i + 1])
                return null;

        var domain = surface.ActiveSurfaceBounds;
        var natural = face.NurbsForm.ActiveSurfaceBounds;
        var naturalAngular = swap ? natural.V : natural.U;
        var direction = swap ? SurfaceParameterAxis.V : SurfaceParameterAxis.U;
        var resolution = FaceUvRegion.ReadResolution(domain);
        var trim = shared.ParameterCurve;
        var curve = BrepCurveGeometry.ToBoundedSpline(trim, new(trim.DomainStart, trim.DomainEnd), 0);
        var first = ReadCoordinates(curve.Evaluate(curve.DomainStart));
        var last = ReadCoordinates(curve.Evaluate(curve.DomainEnd));
        var atMinimum = Math.Abs(first.U - domain.U.Min) <= resolution;
        var seam = atMinimum ? domain.U.Min : domain.U.Max;
        if (!face.NurbsForm.IsPeriodic(direction) ||
            Math.Abs(seam - naturalAngular.Min) <= resolution || Math.Abs(seam - naturalAngular.Max) <= resolution ||
            Math.Abs(first.U - seam) > resolution || Math.Abs(last.U - seam) > resolution ||
            Math.Abs(Math.Min(first.V, last.V) - domain.V.Min) > resolution ||
            Math.Abs(Math.Max(first.V, last.V) - domain.V.Max) > resolution)
            return null;
        foreach (var control in curve.ControlPoints)
            if (Math.Abs(ReadCoordinates(control).U - seam) > resolution)
                return null;
        return new(surface, domain, swap, atMinimum);

        (double U, double V) ReadCoordinates(Point3d uv) => swap ? (uv.Y, uv.X) : (uv.X, uv.Y);
    }

    private static bool TryMeasureAngularTraversal(BSplineCurve arc, Frame3d frame, out double angle)
    {
        angle = 0;
        var start = arc.DomainStart;
        foreach (var end in arc.Knots)
        {
            if (end <= start || end > arc.DomainEnd)
                continue;
            var span = arc.Extract(new(start, end));
            start = end;
            var points = span.ControlPoints;
            var a = Radial(points[0]);
            var b = Radial(points[^1]);
            var sweep = Math.Atan2(frame.ZAxis.Dot(a.Cross(b)), a.Dot(b));
            if (!(Math.Abs(sweep) is > 0 and < Math.PI) || angle != 0 && Math.Sign(angle) != Math.Sign(sweep))
                return false;
            // Each pair contributes with a positive Bernstein factor to N × N' for the rational numerator N.
            // The common angular sign gives monotone traversal within the span's open semicircle.
            var sign = Math.Sign(sweep);
            for (var i = 0; i < points.Length; i++)
                for (var j = i + 1; j < points.Length; j++)
                    if (sign * frame.ZAxis.Dot(Radial(points[i]).Cross(Radial(points[j]))) < 0)
                        return false;
            angle += sweep;
        }
        return angle != 0 && start == arc.DomainEnd;

        Vector3d Radial(Point3d point)
        {
            var offset = point.OffsetFrom(frame.Origin);
            return offset.Subtract(frame.ZAxis.Scale(offset.Dot(frame.ZAxis)));
        }
    }
}
