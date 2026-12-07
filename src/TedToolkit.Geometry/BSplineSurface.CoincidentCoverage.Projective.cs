// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the parameter drop in surface/surface/p3.rs, with the fractional weight rule from nurbs/crv_adv/p2.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private SurfaceCoverMap? ReadProjectiveCoverMap(BSplineSurface other, SurfaceProjector projector, Point2d center,
        bool swap, bool periodU, bool periodV, double tolerance, CancellationToken cancellationToken)
    {
        var source = other.ActiveSurfaceBounds;
        var active = ActiveSurfaceBounds;
        if (!TryDropEnd(!swap, 0, periodU, out var u0) || !TryDropEnd(!swap, 1, periodU, out var u1) ||
            !TryDropEnd(swap, 0, periodV, out var v0) || !TryDropEnd(swap, 1, periodV, out var v1))
            return null;
        var firstU = SnapCover(u0.X, _knotsU, active.Width, periodU);
        var lastU = SnapCover(u1.X, _knotsU, active.Width, periodU);
        var firstV = SnapCover(v0.Y, _knotsV, active.Height, periodV);
        var lastV = SnapCover(v1.Y, _knotsV, active.Height, periodV);
        var target = new Bounds2d(new ParameterInterval(firstU, lastU), new ParameterInterval(firstV, lastV));
        var rateU = ReadRate(center.X, target.U);
        var rateV = ReadRate(center.Y, target.V);
        if (!IsCoverRectangle(target) || !(rateU > 0 && double.IsFinite(rateU) && rateV > 0 && double.IsFinite(rateV)))
            return null;
        return new(source, target, swap, firstU > lastU, firstV > lastV)
        {
            ProjectiveRateU = rateU == 1 ? null : rateU,
            ProjectiveRateV = rateV == 1 ? null : rateV,
        };

        bool TryDropEnd(bool sourceAlongU, double endpoint, bool periodic, out Point2d parameters)
        {
            parameters = center;
            var steps = periodic ? 8 : 1;
            for (var i = 1; i <= steps; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var fraction = double.Lerp(.5, endpoint, (double)i / steps);
                var uv = sourceAlongU ? new Point2d(source.U.Evaluate(fraction), source.Midpoint.Y) :
                    new Point2d(source.Midpoint.X, source.V.Evaluate(fraction));
                if (!projector.TryProject(other.Evaluate(uv.X, uv.Y), out var hit, tolerance, parameters))
                    return false;
                parameters = projector.LiftParametersNear(hit.Parameters, parameters);
            }
            return true;
        }

        static double ReadRate(double middle, ParameterInterval range)
        {
            var rate = (middle - range.Min) / (range.Max - middle);
            // Projection is numerical. Try a nearby dyadic ratio before certifying the remapped net.
            var candidate = Math.ScaleB(Math.Round(Math.ScaleB(rate, 8)), -8);
            return candidate > 0 && Math.Abs(candidate - rate) <= CertifiedGeometry.Gamma(256) * rate ? candidate : rate;
        }
    }

    private static (BSplineSurface Form, double StorageGap)? WriteRoundedCoverForm(
        BSplineSurface original, BSplineSurface controls, SurfaceCoverMap map, CancellationToken cancellationToken)
    {
        var (sourceU, sourceV) = map.SwapAxes ? (map.SourceDomain.V, map.SourceDomain.U) : (map.SourceDomain.U, map.SourceDomain.V);
        if (!ReadProjectiveKnots(map.SwapAxes ? original.KnotsV : original.KnotsU, sourceU, map.TargetDomain.U,
                controls.DegreeU, map.ReverseU, map.ProjectiveRateU, cancellationToken, out var u, out var factorsU, out var driftU) ||
            !ReadProjectiveKnots(map.SwapAxes ? original.KnotsU : original.KnotsV, sourceV, map.TargetDomain.V,
                controls.DegreeV, map.ReverseV, map.ProjectiveRateV, cancellationToken, out var v, out var factorsV, out var driftV))
            return null;
        SplineKnots.ValidateMappedKnots(controls.KnotsU, u);
        SplineKnots.ValidateMappedKnots(controls.KnotsV, v);
        if (map.IsAffine)
        {
            var affine = new BSplineSurface(controls.DegreeU, controls.DegreeV, controls.ControlPoints, u, v, controls.Weights);
            return (affine, MeasureCoverKnotRounding(affine, driftU, driftV));
        }

        var weights = new double[controls.ControlPoints.Length];
        var error = 0d;
        for (var i = 0; i < controls.ControlPointCountU; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var scaleU = ReadControlFactor(factorsU, i, controls.DegreeU);
            for (var j = 0; j < controls.ControlPointCountV; j++)
            {
                var index = i * controls.ControlPointCountV + j;
                var ideal = ((Interval)(controls.Weights.IsEmpty ? 1 : controls.Weights[index]))
                    .TightMultiply(scaleU).TightMultiply(ReadControlFactor(factorsV, j, controls.DegreeV));
                if (!ideal.IsFinite || !(ideal.Low > 0))
                    return null;
                var weight = double.Lerp(ideal.Low, ideal.High, .5);
                if (!(weight > 0 && double.IsFinite(weight)))
                    return null;
                weights[index] = weight;
                var relative = ideal.TightDivide(weight).TightSubtract(1);
                error = Math.Max(error, Math.Max(-relative.Low, relative.High));
            }
        }
        if (!(error < 1))
            return null;
        // Positive weights make the stored point a convex combination of the controls.
        // Relative weight errors of at most e change that point by at most diameter * e/(1-e).
        var written = new BSplineSurface(controls.DegreeU, controls.DegreeV, controls.ControlPoints, u, v, weights);
        var gap = CoverControlDiameter(controls.ControlPoints).TightMultiply(error)
            .TightDivide(((Interval)1).TightSubtract(error)).TightAdd(MeasureCoverKnotRounding(written, driftU, driftV)).High;
        if (!double.IsFinite(gap))
            return null;
        return (written, gap);

        static Interval ReadControlFactor(Interval[] factors, int index, int degree)
        {
            Interval scale = 1;
            for (var j = 1; j <= degree; j++)
                scale = scale.TightMultiply(factors[index + j]);
            return scale;
        }
    }

    private static bool ReadProjectiveKnots(ReadOnlySpan<double> knots, ParameterInterval source, ParameterInterval target,
        int degree, bool reverse, double? rate, CancellationToken cancellationToken, out double[] mapped, out Interval[] factors,
        out double blendDrift)
    {
        mapped = new double[knots.Length];
        factors = new Interval[knots.Length];
        var drift = new double[knots.Length];
        blendDrift = default;
        var (start, end) = reverse ? (source.Max, source.Min) : (source.Min, source.Max);
        var width = ((Interval)source.Max).TightSubtract(source.Min);
        for (var i = 0; i < knots.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var index = reverse ? knots.Length - 1 - i : i;
            var knot = knots[index];
            if (i != 0 && knot == knots[index + (reverse ? 1 : -1)])
            {
                mapped[i] = mapped[i - 1];
                factors[i] = factors[i - 1];
                drift[i] = drift[i - 1];
                continue;
            }
            var fraction = knot == start ? 0 : knot == end ? 1 :
                reverse ? (start - knot) / source.Length : (knot - start) / source.Length;
            var value = SurfaceCoverMap.MapAxis(fraction, target, rate);
            if (!double.IsFinite(value))
                return false;
            mapped[i] = value;
            var fromStart = reverse ? ((Interval)start).TightSubtract(knot) : ((Interval)knot).TightSubtract(start);
            var fromEnd = reverse ? ((Interval)knot).TightSubtract(end) : ((Interval)end).TightSubtract(knot);
            var scaledRight = fromStart.TightMultiply(rate ?? 1);
            var denominator = rate.HasValue ? fromEnd.TightAdd(scaledRight) : width;
            if (!(denominator.Low > 0))
                return false;
            factors[i] = rate.HasValue ? width.TightDivide(denominator) : 1;
            if (knot != start && knot != end &&
                !ExactVectorAlignment.HaveSameProjectiveParameter(knot, start, end, value, target.Min, target.Max, rate ?? 1))
            {
                var targetWidth = ((Interval)target.Max).TightSubtract(target.Min);
                var ideal = targetWidth.TightMultiply(scaledRight.TightDivide(denominator)).TightAdd(target.Min);
                drift[i] = ideal.TightSubtract(value).Magnitude;
            }
        }
        blendDrift = ReadKnotBlendDrift(mapped, drift, degree);
        return double.IsFinite(blendDrift);
    }
}
