// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Bounds the directional flux and its partials for the sweeps in mass/enclosure.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    internal readonly record struct SurfaceSweepJet(Interval Value, Interval U, Interval V, Interval UU, Interval UV, Interval VV)
    {
        public static SurfaceSweepJet operator -(SurfaceSweepJet a, SurfaceSweepJet b) =>
            new(a.Value - b.Value, a.U - b.U, a.V - b.V, a.UU - b.UU, a.UV - b.UV, a.VV - b.VV);

        public static SurfaceSweepJet operator *(SurfaceSweepJet a, SurfaceSweepJet b) =>
            new(a.Value * b.Value, a.U * b.Value + a.Value * b.U, a.V * b.Value + a.Value * b.V,
                a.UU * b.Value + 2 * a.U * b.U + a.Value * b.UU,
                a.UV * b.Value + a.U * b.V + a.V * b.U + a.Value * b.UV,
                a.VV * b.Value + 2 * a.V * b.V + a.Value * b.VV);

        internal SurfaceSweepJet Scale(Interval factor) =>
            new(Value * factor, U * factor, V * factor, UU * factor, UV * factor, VV * factor);
    }

    internal interface ISurfaceSweepField
    {
        bool IsZero { get; }
        SurfaceSweepJet Read(Interval u, Interval v, bool derivatives);
    }

    internal sealed partial class ProjectedFluxField : ISurfaceSweepField
    {
        private readonly FluxPolynomial _numerator;
        private readonly FluxPolynomial _weight;
        private readonly int _weightPower;
        private readonly SweepValueBound? _fluxBound;

        internal ProjectedFluxField(RoundedSplineControl[] controls, int degreeU, int degreeV, BrepMomentPowers powers,
            double? certifiedMargin = null)
        {
            var rational = Array.Exists(controls, control => control.Weight != (Interval)1);
            SupportsFourthOrder = rational && degreeU == 2 && degreeV == 2 && powers.IsVolume;
            var patch = OffsetPolynomialPatch.Read(controls, degreeU, degreeV, rational);
            var numerator = patch.Numerator.Z.Multiply(patch.ReadReducedNormal().Z);
            // The rational normal contributes W³. Each factor in the moment
            // primitive contributes one more W in the denominator.
            for (var i = 0; i < powers.X; i++)
                numerator = numerator.Multiply(patch.Numerator.X);
            for (var i = 0; i < powers.Y; i++)
                numerator = numerator.Multiply(patch.Numerator.Y);
            for (var i = 0; i < powers.Z; i++)
                numerator = numerator.Multiply(patch.Numerator.Z);
            if (powers.Z > 0)
                numerator = numerator.Scale(((Interval)1).TightDivide(powers.Z + 1));
            _numerator = new(numerator);
            _weight = new(patch.Weight ?? OffsetPolynomial.Constant(1));
            _weightPower = 4 + powers.X + powers.Y + powers.Z;
            if (patch.Weight is { } weight && certifiedMargin is { } margin &&
                BoundCenteredQuotients([numerator], weight, _weightPower, margin) is { } ranges)
                _fluxBound = new(ranges[0], margin);
        }

        public bool IsZero => _numerator.Value.Bounds == default;

        public SurfaceSweepJet Read(Interval u, Interval v, bool derivatives)
        {
            var box = new Bounds2d(u.Low, v.Low, u.High, v.High);
            var numerator = _numerator.Read(box, derivatives);
            var weight = _weight.Read(box, derivatives);
            var square = weight.Value.Square();
            var fourth = square.Square();
            var denominator = _weightPower switch
            {
                5 => fourth.TightMultiply(weight.Value),
                6 => fourth.TightMultiply(square),
                _ => fourth,
            };
            var result = DivideByWeight(numerator, weight, denominator, _weightPower, derivatives);
            return _fluxBound is { } bound ? bound.Tighten(result, u, v) : result;
        }
    }

    internal sealed class AreaSweepField : ISurfaceSweepField
    {
        private readonly FluxPolynomial _x;
        private readonly FluxPolynomial _y;
        private readonly FluxPolynomial _z;
        private readonly FluxPolynomial _weight;
        private readonly SweepValueBound? _areaBound;

        internal AreaSweepField(RoundedSplineControl[] controls, int degreeU, int degreeV, double? certifiedMargin = null)
        {
            var rational = Array.Exists(controls, control => control.Weight != (Interval)1);
            var patch = OffsetPolynomialPatch.Read(controls, degreeU, degreeV, rational);
            var normal = patch.ReadReducedNormal();
            _x = new(normal.X);
            _y = new(normal.Y);
            _z = new(normal.Z);
            _weight = new(patch.Weight ?? OffsetPolynomial.Constant(1));
            if (patch.Weight is { } weight && certifiedMargin is { } margin &&
                BoundCenteredQuotients([normal.X, normal.Y, normal.Z], weight, 3, margin) is { } ranges)
            {
                var bound = new RoundedVector3d(ranges[0], ranges[1], ranges[2]).Length();
                if (bound.IsFinite)
                    _areaBound = new(bound, margin);
            }
        }

        public bool IsZero => _x.Value.Bounds == default && _y.Value.Bounds == default && _z.Value.Bounds == default;

        public SurfaceSweepJet Read(Interval u, Interval v, bool derivatives)
        {
            var box = new Bounds2d(u.Low, v.Low, u.High, v.High);
            var x = _x.Read(box, derivatives);
            var y = _y.Read(box, derivatives);
            var z = _z.Read(box, derivatives);
            var weight = _weight.Read(box, derivatives);
            var denominator = weight.Value.Square().TightMultiply(weight.Value);
            var norm = EncloseNormalLength(x, y, z, derivatives);
            var result = DivideByWeight(norm, weight, denominator, 3, derivatives);
            return _areaBound is { } bound ? bound.Tighten(result, u, v) : result;
        }
    }

    private readonly record struct SweepValueBound(Interval Range, double Margin)
    {
        internal SurfaceSweepJet Tighten(SurfaceSweepJet result, Interval u, Interval v)
        {
            if (u.Low < -Margin || u.High > 1 + Margin || v.Low < -Margin || v.High > 1 + Margin)
                return result;
            var lo = Math.Max(result.Value.Low, Range.Low);
            var hi = Math.Min(result.Value.High, Range.High);
            return lo <= hi ? result with { Value = new(lo, hi) } : result;
        }
    }

    private static Interval[]? BoundCenteredQuotients(OffsetPolynomial[] numerators, OffsetPolynomial weight, int exponent,
        double margin)
    {
        var unit = new Bounds2d(0, 0, 1, 1);
        var continuation = new Bounds2d(-margin, -margin, 1 + margin, 1 + margin);
        var weightRange = weight.Restrict(unit, continuation).Bounds;
        Interval denominator = 1;
        for (var i = 0; i < exponent; i++)
            denominator = denominator.TightMultiply(weightRange);
        if (!(weightRange.Low > 0 && denominator.Low > 0 && denominator.IsFinite))
            return null;
        var power = weight;
        for (var i = 1; i < exponent; i++)
            power = power.Multiply(weight);
        var middle = power.AtMiddle();
        var ranges = new Interval[numerators.Length];
        for (var i = 0; i < ranges.Length; i++)
        {
            var sample = numerators[i].AtMiddle().TightDivide(middle);
            if (!sample.IsFinite)
                return null;
            // The residual of N / W^k about a constant retains common factors
            // that would disappear if numerator and denominator were bounded separately.
            var center = double.Lerp(sample.Low, sample.High, .5);
            ranges[i] = numerators[i].Add(power, -center).Restrict(unit, continuation).Bounds
                .TightDivide(denominator).TightAdd(center);
            if (!ranges[i].IsFinite)
                return null;
        }
        return ranges;
    }

    private static SurfaceSweepJet EncloseNormalLength(SurfaceSweepJet x, SurfaceSweepJet y, SurfaceSweepJet z, bool derivatives)
    {
        var normal = new RoundedVector3d(x.Value, y.Value, z.Value);
        var length = normal.Length();
        if (!length.IsFinite)
            length = normal.ScaledLength();
        if (!derivatives)
            return new(length, default, default, default, default, default);
        // The normal can vanish at a pole. Its length is still bounded there
        // and the sweep will subdivide using the range of its integrand.
        if (!(length.Low > 0))
        {
            var unknown = new Interval(double.NegativeInfinity, double.PositiveInfinity);
            return new(length, unknown, unknown, unknown, unknown, unknown);
        }
        var nx = new RoundedVector3d(x.U, y.U, z.U);
        var ny = new RoundedVector3d(x.V, y.V, z.V);
        var lu = normal.Dot(nx).TightDivide(length);
        var lv = normal.Dot(ny).TightDivide(length);
        return new(length, lu, lv,
            Second(nx.LengthSquared(), new(x.UU, y.UU, z.UU), lu.Square()),
            Second(nx.Dot(ny), new(x.UV, y.UV, z.UV), lu * lv),
            Second(ny.LengthSquared(), new(x.VV, y.VV, z.VV), lv.Square()));

        Interval Second(Interval derivativeProduct, RoundedVector3d second, Interval lengthProduct) =>
            (derivativeProduct + normal.Dot(second) - lengthProduct).TightDivide(length);
    }

    private static SurfaceSweepJet DivideByWeight(SurfaceSweepJet numerator, SurfaceSweepJet weight, Interval denominator,
        int power, bool derivatives)
    {
        var value = numerator.Value.TightDivide(denominator);
        if (!derivatives)
            return new(value, default, default, default, default, default);
        // Differentiate N/W^p with respect to the normalized patch parameters.
        var wu = weight.U.TightDivide(weight.Value);
        var wv = weight.V.TightDivide(weight.Value);
        var nu = numerator.U.TightDivide(denominator);
        var nv = numerator.V.TightDivide(denominator);
        return new(value, nu - power * value * wu, nv - power * value * wv,
            Second(numerator.UU, 2 * nu * wu, wu.Square(), weight.UU),
            Second(numerator.UV, nu * wv + nv * wu, wu * wv, weight.UV),
            Second(numerator.VV, 2 * nv * wv, wv.Square(), weight.VV));

        Interval Second(Interval n, Interval mixed, Interval weightProduct, Interval w) =>
            n.TightDivide(denominator) - power * (mixed + value * w.TightDivide(weight.Value)) +
            power * (power + 1) * value * weightProduct;
    }

    private sealed class FluxPolynomial
    {
        private static readonly Bounds2d Unit = new(0, 0, 1, 1);
        private readonly OffsetPolynomial _u;
        private readonly OffsetPolynomial _v;
        private readonly OffsetPolynomial _uu;
        private readonly OffsetPolynomial _uv;
        private readonly OffsetPolynomial _vv;

        internal FluxPolynomial(OffsetPolynomial value)
        {
            Value = value;
            _u = value.Differentiate(alongU: true);
            _v = value.Differentiate(alongU: false);
            _uu = _u.Differentiate(alongU: true);
            _uv = _u.Differentiate(alongU: false);
            _vv = _v.Differentiate(alongU: false);
        }

        internal OffsetPolynomial Value { get; }

        internal SurfaceSweepJet Read(Bounds2d box, bool derivatives)
        {
            var value = Over(Value);
            return derivatives ? new(value, Over(_u), Over(_v), Over(_uu), Over(_uv), Over(_vv))
                : new(value, default, default, default, default, default);

            Interval Over(OffsetPolynomial polynomial) => polynomial.Restrict(Unit, box).Bounds;
        }
    }
}
