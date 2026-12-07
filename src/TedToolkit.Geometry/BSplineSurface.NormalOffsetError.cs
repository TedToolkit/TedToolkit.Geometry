// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts ErrorForms in SolidCore's offset/construction/sheets.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    internal bool CertifyMappedNormalOffset(BSplineSurface form, double distance, double tolerance, OffsetFaceParameterMap map,
        CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();
        if (form.DegreeU != OffsetFitDegree || form.DegreeV != OffsetFitDegree)
            return false;
        foreach (var weight in form._weights)
            if (weight != 1)
                return false;
        var degree = Math.Max(DegreeU, DegreeV);
        var maximumDegree = _weights.Length != 0 ? 8L * degree + 2 * OffsetFitDegree - 2 :
            4L * degree + 2L * Math.Max(degree, OffsetFitDegree) - 2;
        if (maximumDegree > BernsteinSurfacePolynomial.MaximumDegree)
            return false;

        var candidate = map.SwapAxes ? form.SwapUV() : form;
        var uSpans = ReadSpans(candidate._knotsU, OffsetFitDegree, candidate.ActiveSurfaceBounds.U);
        var vSpans = ReadSpans(candidate._knotsV, OffsetFitDegree, candidate.ActiveSurfaceBounds.V);
        var sign = Math.Sign(distance);
        var magnitude = Math.Abs(distance);
        var remaining = 1 << 16;
        foreach (var (u, fitU) in uSpans)
        {
            var mappedU = new ParameterInterval(SnapOffsetParameter(true, map.Origin.X, map.Scale.X, u.Min),
                SnapOffsetParameter(true, map.Origin.X, map.Scale.X, u.Max));
            if (!TryReadOffsetBaseSpan(_knotsU, DegreeU, mappedU, out var baseU))
                return false;
            foreach (var (v, fitV) in vSpans)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var mappedV = new ParameterInterval(SnapOffsetParameter(false, map.Origin.Y, map.Scale.Y, v.Min),
                    SnapOffsetParameter(false, map.Origin.Y, map.Scale.Y, v.Max));
                if (!TryReadOffsetBaseSpan(_knotsV, DegreeV, mappedV, out var baseV))
                    return false;
                var origin = _controlPoints[(baseU - DegreeU) * _countV + baseV - DegreeV];
                var basis = OffsetPolynomialPatch.Read(ExtractSectionControls(this, new(mappedU, mappedV), baseU, baseV, origin, 1),
                    DegreeU, DegreeV, _weights.Length != 0);
                var controls = ExtractSectionControls(candidate, new(u, v), fitU, fitV, origin, 1);
                OrientOffsetControls(controls, map.Scale.X < 0, map.Scale.Y < 0);
                var fit = OffsetPolynomialPatch.Read(controls, OffsetFitDegree, OffsetFitDegree, rational: false).Numerator;
                if (!Certify(OffsetErrorForms.Read(basis, fit, sign, magnitude), 0))
                    return false;
            }
        }
        return true;

        bool Certify(OffsetErrorForms error, int depth)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (remaining-- <= 0)
                return false;
            if (error.Bound(magnitude) <= tolerance)
                return true;
            if (depth >= 8)
                return false;
            var (first, second) = error.Split(alongU: (depth & 1) == 0);
            return Certify(first, depth + 1) && Certify(second, depth + 1);
        }
    }

    internal double SnapOffsetParameter(bool alongU, double origin, double scale, double parameter)
    {
        var knots = alongU ? _knotsU.AsSpan() : _knotsV.AsSpan();
        var mapped = origin + scale * parameter;
        if (!double.IsFinite(mapped))
            return mapped;
        var index = knots.BinarySearch(mapped);
        if (index >= 0)
            return mapped;
        var rounded = ((Interval)scale).TightMultiply(parameter).TightAdd(origin);
        var next = ~index;
        if (next > 0 && rounded.Low <= knots[next - 1])
            return knots[next - 1];
        return next < knots.Length && knots[next] <= rounded.High ? knots[next] : mapped;
    }

    private static bool TryReadOffsetBaseSpan(ReadOnlySpan<double> knots, int degree, ParameterInterval range, out int span)
    {
        span = 0;
        if (!(knots[degree] <= range.Min && range.Min < range.Max && range.Max <= knots[knots.Length - degree - 1]))
            return false;
        span = SplineBasis.FindSpan(knots, degree, range.Min);
        return range.Max <= knots[span + 1];
    }

    private static void OrientOffsetControls(RoundedSplineControl[] controls, bool reverseU, bool reverseV)
    {
        const int width = OffsetFitDegree + 1;
        if (reverseU)
            for (var i = 0; i < width / 2; i++)
                for (var j = 0; j < width; j++)
                    (controls[i * width + j], controls[(width - 1 - i) * width + j]) =
                        (controls[(width - 1 - i) * width + j], controls[i * width + j]);
        if (reverseV)
            for (var i = 0; i < width; i++)
                Array.Reverse(controls, i * width, width);
    }

    private (double Bound, List<double> AddU, List<double> AddV) ReadOffsetFitError(BSplineSurface candidate, int sign,
        double distance, double tolerance, CancellationToken cancellationToken)
    {
        var worst = 0d;
        var addU = new List<double>();
        var addV = new List<double>();
        var uSpans = ReadSpans(candidate._knotsU, OffsetFitDegree, candidate.ActiveSurfaceBounds.U);
        var vSpans = ReadSpans(candidate._knotsV, OffsetFitDegree, candidate.ActiveSurfaceBounds.V);
        foreach (var (u, fitU) in uSpans)
        {
            var basisU = SplineBasis.FindSpan(_knotsU, DegreeU, u.Min);
            foreach (var (v, fitV) in vSpans)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var basisV = SplineBasis.FindSpan(_knotsV, DegreeV, v.Min);
                var origin = _controlPoints[(basisU - DegreeU) * _countV + basisV - DegreeV];
                var box = new Bounds2d(u, v);
                var basis = OffsetPolynomialPatch.Read(ExtractSectionControls(this, box, basisU, basisV, origin, 1),
                    DegreeU, DegreeV, _weights.Length != 0);
                var fit = OffsetPolynomialPatch.Read(ExtractSectionControls(candidate, box, fitU, fitV, origin, 1),
                    OffsetFitDegree, OffsetFitDegree, rational: false).Numerator;
                var forms = OffsetErrorForms.Read(basis, fit, sign, distance);
                var bound = forms.Bound(distance);
                if (bound > tolerance)
                {
                    var (firstU, secondU) = forms.Split(alongU: true);
                    var (firstV, secondV) = forms.Split(alongU: false);
                    var alongU = Math.Max(firstU.Bound(distance), secondU.Bound(distance));
                    var alongV = Math.Max(firstV.Bound(distance), secondV.Bound(distance));
                    bound = Math.Min(bound, Math.Min(alongU, alongV));
                    if (bound > tolerance)
                        bound = Math.Min(bound, Math.Max(BoundHalves(firstU), BoundHalves(secondU)));
                    if (bound > tolerance)
                    {
                        if (alongU <= alongV)
                            AddMidpoint(u, addU);
                        if (alongV < alongU || !double.IsFinite(alongU) && !double.IsFinite(alongV))
                            AddMidpoint(v, addV);
                    }
                }
                worst = Math.Max(worst, bound);
            }
        }
        return (worst, addU, addV);

        double BoundHalves(OffsetErrorForms source)
        {
            var (a, b) = source.Split(alongU: false);
            return Math.Max(a.Bound(distance), b.Bound(distance));
        }

        static void AddMidpoint(ParameterInterval range, List<double> adds)
        {
            var middle = range.Midpoint;
            if (middle > range.Min && middle < range.Max)
                adds.Add(middle);
        }
    }

    private sealed record OffsetErrorForms(OffsetPolynomial RadialExcess, OffsetPolynomial TangentialNumerator,
        OffsetPolynomial NormalSquared, OffsetPolynomial Side, OffsetPolynomial? Weight)
    {
        internal static OffsetErrorForms Read(OffsetPolynomialPatch basis, OffsetPolynomialVector fit, int sign, double distance)
        {
            var weight = basis.Weight;
            var difference = (weight is null ? fit : fit.Multiply(weight)).Subtract(basis.Numerator);
            var normal = basis.ReadReducedNormal();
            var radial = difference.Dot(difference).Add(weight is null ? OffsetPolynomial.Constant(1) : weight.Multiply(weight),
                -1 * ((Interval)distance).Square());
            // The cross product gives the tangential displacement directly. Using the reduced
            // normal cancels the same positive weight from the numerator and denominator.
            var crossed = difference.Cross(normal);
            return new(radial, crossed.Dot(crossed), normal.Dot(normal), difference.Dot(normal).Scale(sign), weight);
        }

        internal double Bound(double distance)
        {
            var minWeight = Weight?.Bounds.Low ?? 1;
            var minNormal = NormalSquared.Bounds.Low;
            if (!(minWeight > 0 && minNormal > 0 && Side.Bounds.Low > 0))
                return double.PositiveInfinity;
            var weightSquared = ((Interval)minWeight).Square();
            var radial = ((Interval)RadialExcess.Bounds.Magnitude).TightDivide(weightSquared);
            var tangentialSquared = ((Interval)Math.Max(0, TangentialNumerator.Bounds.High))
                .TightDivide(((Interval)minNormal).TightMultiply(weightSquared));
            if (!radial.IsFinite || !tangentialSquared.IsFinite)
                return double.PositiveInfinity;
            var tangential = Interval.Outward(0, Math.Sqrt(tangentialSquared.High));
            // On the certified side of the normal, |lambda + d| >= |d| for the radial component lambda.
            return tangential.TightAdd(radial.TightAdd(tangentialSquared).TightDivide(distance)).High;
        }

        internal (OffsetErrorForms Before, OffsetErrorForms After) Split(bool alongU)
        {
            var (a, b) = RadialExcess.Split(alongU);
            var (c, d) = TangentialNumerator.Split(alongU);
            var (e, f) = NormalSquared.Split(alongU);
            var (g, h) = Side.Split(alongU);
            var w = Weight?.Split(alongU);
            return (new(a, c, e, g, w?.Before), new(b, d, f, h, w?.After));
        }
    }
}
