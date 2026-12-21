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
        var mappedUSpans = ReadMappedSpans(uSpans, alongU: true);
        var mappedVSpans = ReadMappedSpans(vSpans, alongU: false);

        // Every cell of the allocated net has an independent root certificate. Keep the old
        // subdivision allowance for descendants, so even a regular net beyond 65536 cells is read whole.
        var remainingDescendants = 1 << 16;
        var rootCount = (long)uSpans.Length * vSpans.Length;
        var parallel = rootCount > OffsetPreparationBatchSize;
        var window = parallel ? OffsetPreparationBatchSize : 1;
        for (long first = 0; first < rootCount; first += window)
        {
            var count = (int)Math.Min(window, rootCount - first);
            var roots = MapOffsetWork(count, parallel, i => PrepareMappedRoot(first + i), cancellationToken);
            foreach (var root in roots)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var prepared = root.Read();
                if (!prepared.Mapped || prepared.Uncertified is { } error && !Certify(error, 0))
                    return false;
            }
        }
        return true;

        OffsetWorkResult<(ParameterInterval Interval, int Span)?>[] ReadMappedSpans(
            (ParameterInterval Interval, int Span)[] spans, bool alongU)
        {
            var knots = alongU ? _knotsU : _knotsV;
            var axisDegree = alongU ? DegreeU : DegreeV;
            var origin = alongU ? map.Origin.X : map.Origin.Y;
            var scale = alongU ? map.Scale.X : map.Scale.Y;
            // Defer each axis result until its first root reads it, so an invalid later span
            // does not take precedence over an earlier cell's failed certificate or exception.
            return MapOffsetWork<(ParameterInterval Interval, int Span)?>(spans.Length, false, i =>
            {
                var interval = spans[i].Interval;
                var range = new ParameterInterval(SnapOffsetParameter(alongU, origin, scale, interval.Min),
                    SnapOffsetParameter(alongU, origin, scale, interval.Max));
                return TryReadOffsetBaseSpan(knots, axisDegree, range, out var span) ? (range, span) : null;
            }, cancellationToken);
        }

        PreparedMappedOffsetRoot PrepareMappedRoot(long index)
        {
            var i = (int)(index / vSpans.Length);
            var j = (int)(index % vSpans.Length);
            var (u, fitU) = uSpans[i];
            var (v, fitV) = vSpans[j];
            if (mappedUSpans[i].Read() is not { } mappedBaseU || mappedVSpans[j].Read() is not { } mappedBaseV)
                return default;
            var (mappedU, baseU) = mappedBaseU;
            var (mappedV, baseV) = mappedBaseV;
            var origin = _controlPoints[(baseU - DegreeU) * _countV + baseV - DegreeV];
            var basis = OffsetPolynomialPatch.Read(ExtractSectionControls(this, new(mappedU, mappedV), baseU, baseV, origin, 1),
                DegreeU, DegreeV, _weights.Length != 0);
            var controls = ExtractSectionControls(candidate, new(u, v), fitU, fitV, origin, 1);
            OrientOffsetControls(controls, map.Scale.X < 0, map.Scale.Y < 0);
            var fit = OffsetPolynomialPatch.Read(controls, OffsetFitDegree, OffsetFitDegree, rational: false).Numerator;
            var error = OffsetErrorForms.Read(basis, fit, sign, magnitude);
            return new(true, error.Bound(magnitude) <= tolerance ? null : error);
        }

        bool Certify(OffsetErrorForms error, int depth)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (depth != 0 && remainingDescendants-- <= 0)
                return false;
            if (error.Bound(magnitude) <= tolerance)
                return true;
            if (depth >= 8)
                return false;
            var (first, second) = error.Split(alongU: (depth & 1) == 0);
            return Certify(first, depth + 1) && Certify(second, depth + 1);
        }
    }

    private readonly record struct PreparedMappedOffsetRoot(bool Mapped, OffsetErrorForms? Uncertified);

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
        var uSpans = ReadSpans(candidate._knotsU, OffsetFitDegree, candidate.ActiveSurfaceBounds.U);
        var vSpans = ReadSpans(candidate._knotsV, OffsetFitDegree, candidate.ActiveSurfaceBounds.V);
        var rows = MapOffsetWork(uSpans.Length, (long)uSpans.Length * vSpans.Length > OffsetPreparationBatchSize,
            ReadRow, cancellationToken);
        var worst = 0d;
        var addU = new List<double>();
        var addV = new List<double>();
        foreach (var row in rows)
        {
            var (bound, splitU, splitV) = row.Read();
            worst = Math.Max(worst, bound);
            addU.AddRange(splitU);
            addV.AddRange(splitV);
        }
        return (worst, addU, addV);

        (double Bound, List<double> AddU, List<double> AddV) ReadRow(int index)
        {
            var (u, fitU) = uSpans[index];
            var rowWorst = 0d;
            var rowAddU = new List<double>();
            var rowAddV = new List<double>();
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
                            AddMidpoint(u, rowAddU);
                        if (alongV < alongU || !double.IsFinite(alongU) && !double.IsFinite(alongV))
                            AddMidpoint(v, rowAddV);
                    }
                }
                rowWorst = Math.Max(rowWorst, bound);
            }
            return (rowWorst, rowAddU, rowAddV);
        }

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
