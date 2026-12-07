// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the offset error forms in SolidCore's offset/construction/sheets.rs.

using System.Diagnostics.CodeAnalysis;
using Interval = TedToolkit.Geometry.RoundedInterval;
using Polynomial = TedToolkit.Geometry.BernsteinSurfacePolynomial;

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    internal bool TryBuildCertifiedConicOffset(HomogeneousBSplineCurve leader, ExactRoundLeaderMap map, double ratio,
        double distance, double tolerance, CancellationToken cancellationToken,
        [NotNullWhen(true)] out BSplineSurface? result, out double deviation)
    {
        result = null;
        deviation = 0;
        var swapped = map.Axis == SurfaceParameterAxis.V;
        var working = swapped ? SwapUV() : this;
        var bounds = working.ActiveSurfaceBounds;
        var along = ReadSpans(working._knotsU, working.DegreeU, bounds.U);
        var across = ReadSpans(working._knotsV, working.DegreeV, bounds.V);
        if (leader.Degree != 2 || working.DegreeU > 6 || working.DegreeV != 2 ||
            along.Length is < 1 or > 32 || across.Length != 1 ||
            !IsContinuousDomain(working._knotsU, working.DegreeU, bounds.U.Min, bounds.U.Max))
            return false;

        var patches = working.DecomposeToBezierPatches();
        var leaderKnots = ExactCanalCertificate.SpanEnds(leader);
        var products = new BSplineSurface[along.Length];
        var priorWeight = 0d;
        var origin = working._controlPoints[0];
        for (var i = 0; i < along.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!TryReadConicLeaderPiece(leader, leaderKnots, map, along[i].Interval, out var center) ||
                !TryBuildConicOffsetPiece(patches[i, 0], center, origin, ratio, ref priorWeight, out var product))
                return false;
            products[i] = product;
        }

        var joined = products.Length == 1 ? products[0] : JoinSweepPatches(products, preserveParameters: true);
        var candidate = swapped ? joined.SwapUV() : joined;
        if (!TryCertifyConicOffsetCandidate(candidate, distance, tolerance, cancellationToken, out deviation))
            return false;
        result = candidate;
        return true;
    }

    private static bool TryReadConicLeaderPiece(HomogeneousBSplineCurve leader, double[] knots, ExactRoundLeaderMap map,
        ParameterInterval along, [NotNullWhen(true)] out HomogeneousBSplineCurve? piece)
    {
        piece = null;
        var first = map.Offset + map.Scale * along.Min;
        var last = map.Offset + map.Scale * along.Max;
        var middle = first + (last - first) * .5;
        var span = Array.BinarySearch(knots, middle);
        if (span < 0)
            span = ~span - 1;
        if (span < 0 || span >= knots.Length - 1)
            return false;

        // The round certificate already checked the affine splice. Limit the proposal to
        // its selected leader span and certify the completed form in the original chart.
        var start = Math.Clamp(first, knots[span], knots[span + 1]);
        var end = Math.Clamp(last, knots[span], knots[span + 1]);
        if (start == end)
            return false;
        piece = leader.Extract(new(start, end));
        if (start > end)
            piece = piece.Reverse();
        return piece.ControlPoints.Length == leader.Degree + 1;
    }

    private static bool TryBuildConicOffsetPiece(BSplineSurface source, HomogeneousBSplineCurve center, Point3d origin,
        double ratio, ref double priorWeight, [NotNullWhen(true)] out BSplineSurface? result)
    {
        result = null;
        var surfaceControls = new Vector3d[source._controlPoints.Length];
        var surfaceWeights = new double[surfaceControls.Length];
        for (var i = 0; i < surfaceControls.Length; i++)
        {
            var weight = source._weights.Length == 0 ? 1 : source._weights[i];
            surfaceWeights[i] = weight;
            surfaceControls[i] = source._controlPoints[i].OffsetFrom(origin).Scale(weight);
        }

        var centerControls = new Vector3d[center.ControlPoints.Length];
        var centerWeights = new double[centerControls.Length];
        for (var i = 0; i < centerControls.Length; i++)
        {
            var control = center.ControlPoints[i];
            if (!(control.Weight > 0 && double.IsFinite(control.Weight)))
                return false;
            centerWeights[i] = control.Weight;
            centerControls[i] = control.Numerator.Subtract(origin.OffsetFrom(default).Scale(control.Weight));
        }

        var alongDegree = source.DegreeU;
        var acrossDegree = source.DegreeV;
        var leaderDegree = center.Degree;
        var surfaceWeight = new Polynomial(alongDegree, acrossDegree, surfaceWeights.AsSpan());
        var leaderWeight = new Polynomial(leaderDegree, 0, centerWeights.AsSpan());
        var weights = surfaceWeight.Multiply(leaderWeight).Coefficients.ToArray();
        // (ratio S + (1 - ratio) C) has homogeneous denominator W V. Construct a proposal
        // in doubles. The completed stored net is verified independently with outward rounding.
        var x = Blend(component => component.X);
        var y = Blend(component => component.Y);
        var z = Blend(component => component.Z);
        var points = new Point3d[weights.Length];
        var weightScale = priorWeight == 0 ? 1 : priorWeight / weights[0];
        for (var i = 0; i < weights.Length; i++)
        {
            var weight = weights[i];
            points[i] = origin.Along(new(x.Coefficients[i], y.Coefficients[i], z.Coefficients[i]), 1 / weight);
            weights[i] *= weightScale;
            if (!(weights[i] > 0 && double.IsFinite(weights[i])) || !points[i].IsFinite)
                return false;
        }
        priorWeight = weights[^(acrossDegree + 1)];
        var domain = source.ActiveSurfaceBounds.U;
        var productDegree = alongDegree + leaderDegree;
        var knots = new double[2 * (productDegree + 1)];
        knots.AsSpan(0, productDegree + 1).Fill(domain.Min);
        knots.AsSpan(productDegree + 1).Fill(domain.Max);
        result = new(productDegree, acrossDegree, points, knots, source._knotsV, weights);
        return true;

        Polynomial Blend(Func<Vector3d, double> component) =>
            new Polynomial(alongDegree, acrossDegree, Array.ConvertAll(surfaceControls, point => component(point)).AsSpan())
                .Multiply(leaderWeight).Scale(ratio).AddScaled(
                    new Polynomial(leaderDegree, 0, Array.ConvertAll(centerControls, point => component(point)).AsSpan())
                        .Multiply(surfaceWeight),
                    1 - ratio);
    }

    private bool TryCertifyConicOffsetCandidate(BSplineSurface candidate, double distance, double tolerance,
        CancellationToken cancellationToken, out double deviation)
    {
        deviation = 0;
        var bounds = ActiveSurfaceBounds;
        if (bounds != candidate.ActiveSurfaceBounds)
            return false;

        var remaining = 1 << 12;
        var worst = 0d;
        var magnitude = Math.Abs(distance);
        var sign = Math.Sign(distance);
        var candidateU = ReadSpans(candidate._knotsU, candidate.DegreeU, bounds.U);
        var candidateV = ReadSpans(candidate._knotsV, candidate.DegreeV, bounds.V);
        foreach (var (u, fitU) in candidateU)
        foreach (var (v, fitV) in candidateV)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!TryReadOffsetBaseSpan(_knotsU, DegreeU, u, out var sourceU) ||
                !TryReadOffsetBaseSpan(_knotsV, DegreeV, v, out var sourceV))
                return false;
            var box = new Bounds2d(u, v);
            var origin = _controlPoints[(sourceU - DegreeU) * _countV + sourceV - DegreeV];
            var basis = OffsetPolynomialPatch.Read(ExtractSectionControls(this, box, sourceU, sourceV, origin, 1),
                DegreeU, DegreeV, rational: true);
            var fit = OffsetPolynomialPatch.Read(ExtractSectionControls(candidate, box, fitU, fitV, origin, 1),
                candidate.DegreeU, candidate.DegreeV, rational: true);
            var weight = basis.Weight!.Multiply(fit.Weight!);
            var sourceNormal = basis.ReadReducedNormal();
            var alignment = sourceNormal.Dot(fit.ReadReducedNormal());
            var delta = fit.Numerator.Multiply(basis.Weight!).Subtract(basis.Numerator.Multiply(fit.Weight!));
            var radial = delta.Dot(delta).Add(weight.Multiply(weight), ((Interval)magnitude).Square().TightMultiply(-1));
            var crossed = delta.Cross(sourceNormal);
            var error = new OffsetErrorForms(radial, crossed.Dot(crossed),
                sourceNormal.Dot(sourceNormal), delta.Dot(sourceNormal).Scale(sign), weight);
            if (!CertifyCell(error, alignment, 0))
                return false;
        }

        deviation = worst;
        return true;

        bool CertifyCell(OffsetErrorForms error, OffsetPolynomial alignment, int depth)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (remaining-- <= 0 || alignment.Bounds.High <= 0)
                return false;
            var bound = error.Bound(magnitude);
            if (alignment.Bounds.Low > 0 && bound <= tolerance)
            {
                worst = Math.Max(worst, bound);
                return true;
            }

            if (depth >= 12)
                return false;
            var alongU = (depth & 1) == 0;
            var (before, after) = error.Split(alongU);
            var (left, right) = alignment.Split(alongU);
            return CertifyCell(before, left, depth + 1) && CertifyCell(after, right, depth + 1);
        }
    }
}
