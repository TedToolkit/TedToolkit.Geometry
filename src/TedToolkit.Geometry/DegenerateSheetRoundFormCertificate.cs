// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System;

namespace TedToolkit.Geometry;

internal static class DegenerateSheetRoundFormCertificate
{
    internal static bool TryCertify(BSplineSurface form, double reach, out double bound, CancellationToken token = default)
    {
        bound = 0;
        if (form.DegreeU != 3 || form.DegreeV != 2 || form.ControlPointCountV != 3 || form.Weights.IsEmpty ||
            form.DomainU.Start != 0 || form.DomainU.End != DegenerateSheetRoundGeometry.EndStation || form.KnotsV is not [0, 0, 0, 1, 1, 1] ||
            (form.ControlPointCountU - 1) % 3 != 0)
            return false;
        var patches = (form.ControlPointCountU - 1) / 3;
        const int samplesPerSpan = 64;
        var controls = new Homogeneous[12];
        for (var patch = 0; patch < patches; patch++)
        {
            token.ThrowIfCancellationRequested();
            var knots = form.KnotsU;
            var start = knots[3 * patch + 3];
            var end = knots[3 * patch + 4];
            if (!(end > start) || knots[3 * patch + 1] != start || knots[3 * patch + 2] != start ||
                knots[3 * patch + 5] != end || knots[3 * patch + 6] != end)
                return false;
            var weightLower = double.PositiveInfinity;
            for (var i = 0; i < controls.Length; i++)
            {
                var offset = 9 * patch + i;
                var point = form.ControlPoints[offset];
                RoundedInterval weight = form.Weights[offset];
                controls[i] = new(weight * point.X, weight * point.Y, weight * point.Z, weight);
                weightLower = Math.Min(weightLower, weight.Low);
            }

            for (var tile = 0; tile < samplesPerSpan; tile++)
            {
                var lo = double.Lerp(start, end, tile / (double)samplesPerSpan);
                var hi = double.Lerp(start, end, (tile + 1d) / samplesPerSpan);
                var mid = lo + (hi - lo) * .5;
                if (!TryEnclose(lo, hi, out var truth) || !TryEnclose(mid, mid, out var anchor))
                    return false;
                var t = Normalize(new(lo, hi), start, end);
                var at = Normalize(mid, start, end);
                var distance = RoundedInterval.Outward(lo - mid, hi - mid);
                var exact = truth.Right.Value.Hull(truth.Middle.Value).Hull(truth.Left.Value);
                if (!(weightLower > 0 && exact.W.Low > 0))
                    return false;
                var differences = Difference(0, truth.Right, anchor.Right).Hull(Difference(1, truth.Middle, anchor.Middle))
                    .Hull(Difference(2, truth.Left, anchor.Left));
                // Both charts have the same three nonnegative quadratic section basis functions.
                // Each coefficient residual bounds its contribution to the entire rational section.
                var ratio = new RoundedVector3d(AxisGap(differences.X, exact.X), AxisGap(differences.Y, exact.Y), AxisGap(differences.Z, exact.Z));
                bound = Math.Max(bound, ratio.ScaledLength().High);

                RoundedInterval AxisGap(RoundedInterval delta, RoundedInterval coordinate) =>
                    (delta.Magnitude + (coordinate / exact.W).Magnitude * (RoundedInterval)differences.W.Magnitude) / weightLower;

                Homogeneous Difference(int row, HomogeneousJet exactRow, HomogeneousJet anchorRow)
                {
                    var c0 = controls[row];
                    var c1 = controls[row + 3];
                    var c2 = controls[row + 6];
                    var c3 = controls[row + 9];
                    var a = Interpolate(c0, c1, at);
                    var b = Interpolate(c1, c2, at);
                    var c = Interpolate(c2, c3, at);
                    var anchorDifference = Interpolate(Interpolate(a, b, at), Interpolate(b, c, at), at) - anchorRow.Value;
                    var rate = (RoundedInterval)3 / ((RoundedInterval)end - start);
                    var d0 = (c1 - c0) * rate;
                    var d1 = (c2 - c1) * rate;
                    var d2 = (c3 - c2) * rate;
                    // Horner form leaves a constant derivative constant on an interval.
                    var approximateDerivative = d0 + ((d1 - d0) * 2 + (d2 - d1 * 2 + d0) * t) * t;
                    return anchorDifference + (approximateDerivative - exactRow.Derivative) * distance;
                }
            }
        }
        return bound <= reach;
    }

    private static bool TryEnclose(double left, double right, out SectionRows section)
    {
        section = default;
        // The contact residual is strictly decreasing in q and its partial derivative in v is nonpositive.
        // Enclose the unique root by certifying signs on either side of the roots at both endpoints.
        var lower = DegenerateSheetRoundGeometry.At(right).Q - 2e-13;
        var upper = DegenerateSheetRoundGeometry.At(left).Q + 2e-13;
        if (!(Residual(new(right, 0), new(lower, 0)).Value.Low > 0 && Residual(new(left, 0), new(upper, 0)).Value.High < 0))
            return false;
        var station = new RoundedInterval(left, right);
        var contact = new RoundedInterval(lower, upper);
        var partialV = Residual(new(station, 1), new(contact, 0)).Derivative;
        var partialQ = Residual(new(station, 0), new(contact, 1)).Derivative;
        if (!(partialQ.High < 0))
            return false;
        var v = new Jet(station, 1);
        var q = new Jet(contact, (0d - partialV) / partialQ);
        var w = Length(v, q);
        var a = 2 * v * v * q / w;
        var k = (1 - a * a).Sqrt();
        var x = 5 * (1 - q);
        var y = 5 * (v - 1);
        var z = 5 * v * v * q * q;
        var scaledRise = .5 / w * (1 / k - k);
        section = new(Row(x, y, z, 1), Row(0, k * y - 2 * v * q * q * scaledRise, k * z + scaledRise, k), Row(0 - x, y, z, 1));
        return true;
    }

    private static Jet Residual(Jet v, Jet q) => 5 * (1 - q) - v * v * q / Length(v, q);
    private static Jet Length(Jet v, Jet q) => (1 + 4 * v * v * q * q * (v * v + q * q)).Sqrt();
    private static RoundedInterval Normalize(RoundedInterval parameter, double start, double end) =>
        (parameter - start) / ((RoundedInterval)end - start);
    private static Homogeneous Interpolate(Homogeneous a, Homogeneous b, RoundedInterval t) => a + (b - a) * t;
    private static HomogeneousJet Row(Jet x, Jet y, Jet z, Jet w) =>
        new(new(x.Value, y.Value, z.Value, w.Value), new(x.Derivative, y.Derivative, z.Derivative, w.Derivative));

    private readonly record struct SectionRows(HomogeneousJet Right, HomogeneousJet Middle, HomogeneousJet Left);
    private readonly record struct HomogeneousJet(Homogeneous Value, Homogeneous Derivative);

    private readonly record struct Homogeneous(RoundedInterval X, RoundedInterval Y, RoundedInterval Z, RoundedInterval W)
    {
        public Homogeneous Hull(Homogeneous other) => new(X.Hull(other.X), Y.Hull(other.Y), Z.Hull(other.Z), W.Hull(other.W));
        public static Homogeneous operator +(Homogeneous a, Homogeneous b) => new(a.X + b.X, a.Y + b.Y, a.Z + b.Z, a.W + b.W);
        public static Homogeneous operator -(Homogeneous a, Homogeneous b) => new(a.X - b.X, a.Y - b.Y, a.Z - b.Z, a.W - b.W);
        public static Homogeneous operator *(Homogeneous value, RoundedInterval scale) => new(value.X * scale, value.Y * scale, value.Z * scale, value.W * scale);
    }

    private readonly record struct Jet(RoundedInterval Value, RoundedInterval Derivative)
    {
        public static implicit operator Jet(double value) => new(value, 0);
        public static Jet operator +(Jet a, Jet b) => new(a.Value + b.Value, a.Derivative + b.Derivative);
        public static Jet operator -(Jet a, Jet b) => new(a.Value - b.Value, a.Derivative - b.Derivative);
        public static Jet operator *(Jet a, Jet b) => new(a.Value * b.Value, a.Derivative * b.Value + a.Value * b.Derivative);
        public static Jet operator /(Jet a, Jet b) => new(a.Value / b.Value,
            (a.Derivative * b.Value - a.Value * b.Derivative) / b.Value.Square());
        public Jet Sqrt()
        {
            if (!(Value.Low > 0))
                throw new ArithmeticException("The regular homogeneous section could not be enclosed.");
            var root = RoundedInterval.Outward(Math.Sqrt(Value.Low), Math.Sqrt(Value.High));
            return new(root, Derivative / (2 * root));
        }
    }
}
