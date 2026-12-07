// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the centred rational partials used by SolidCore's mass/enclosure.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    internal sealed class SweepPartialsField : ISurfaceSweepField
    {
        private readonly DerivativeNet[] _homogeneous = new DerivativeNet[10];
        private readonly bool _area;
        private readonly BrepMomentPowers _powers;

        internal SweepPartialsField(RoundedSplineControl[] controls, int degreeU, int degreeV, bool area, BrepMomentPowers powers)
        {
            _area = area;
            _powers = powers;
            _homogeneous[0] = new(degreeU, degreeV, controls);
            for (var order = 1; order <= 3; order++)
            for (var v = 0; v <= order; v++)
            {
                var u = order - v;
                _homogeneous[Index(u, v)] = u == 0 ? _homogeneous[Index(0, v - 1)].Differentiate(alongU: false)
                    : _homogeneous[Index(u - 1, v)].Differentiate(alongU: true);
            }
        }

        public bool IsZero => false;

        public SurfaceSweepJet Read(Interval u, Interval v, bool derivatives)
        {
            var order = derivatives ? 3 : 1;
            Span<RoundedSplineControl> net = stackalloc RoundedSplineControl[10];
            Span<RoundedVector3d> projected = stackalloc RoundedVector3d[10];
            for (var i = 0; i <= order; i++)
            for (var j = 0; j <= i; j++)
            {
                var a = i - j;
                var b = j;
                var slot = Index(a, b);
                var homogeneous = _homogeneous[slot].Read(u, v);
                net[slot] = homogeneous;
                if (!(net[0].Weight.Low > 0))
                {
                    var unknown = new Interval(double.NegativeInfinity, double.PositiveInfinity);
                    return new(unknown, unknown, unknown, unknown, unknown, unknown);
                }
                var value = new RoundedVector3d(homogeneous.X, homogeneous.Y, homogeneous.Z);
                // Differentiate N = W S. This keeps every derivative net at
                // the original spline degree, even for weighted second moments.
                for (var k = 0; k <= a; k++)
                for (var l = 0; l <= b; l++)
                {
                    if (k + l == 0)
                        continue;
                    var coefficient = RoundedBernstein.Binomial(a, k) * RoundedBernstein.Binomial(b, l);
                    value -= projected[Index(a - k, b - l)] * net[Index(k, l)].Weight.TightMultiply(coefficient);
                }
                projected[slot] = value / net[0].Weight;
            }

            var xu = ReadJet(projected, 0, 1, 0, derivatives);
            var xv = ReadJet(projected, 0, 0, 1, derivatives);
            var yu = ReadJet(projected, 1, 1, 0, derivatives);
            var yv = ReadJet(projected, 1, 0, 1, derivatives);
            var normalZ = xu * yv - yu * xv;
            if (_area)
            {
                var zu = ReadJet(projected, 2, 1, 0, derivatives);
                var zv = ReadJet(projected, 2, 0, 1, derivatives);
                return EncloseNormalLength(yu * zv - zu * yv, zu * xv - xu * zv, normalZ, derivatives);
            }

            var flux = normalZ * Power(ReadJet(projected, 2, 0, 0, derivatives), _powers.Z + 1);
            if (_powers.X > 0)
                flux *= Power(ReadJet(projected, 0, 0, 0, derivatives), _powers.X);
            if (_powers.Y > 0)
                flux *= Power(ReadJet(projected, 1, 0, 0, derivatives), _powers.Y);
            return _powers.Z == 0 ? flux : flux.Scale(((Interval)1).TightDivide(_powers.Z + 1));
        }

        private static SurfaceSweepJet Power(SurfaceSweepJet value, int exponent)
        {
            if (exponent == 1)
                return value;
            var square = value * value;
            square = square with { Value = value.Value.Square() };
            return exponent == 2 ? square : square * value;
        }

        private static SurfaceSweepJet ReadJet(ReadOnlySpan<RoundedVector3d> projected, int axis, int u, int v, bool derivatives)
        {
            var value = Component(projected[Index(u, v)], axis);
            return derivatives ? new(value, Component(projected[Index(u + 1, v)], axis), Component(projected[Index(u, v + 1)], axis),
                Component(projected[Index(u + 2, v)], axis), Component(projected[Index(u + 1, v + 1)], axis),
                Component(projected[Index(u, v + 2)], axis)) : new(value, default, default, default, default, default);

            static Interval Component(RoundedVector3d value, int axis) => axis == 0 ? value.X : axis == 1 ? value.Y : value.Z;
        }

        private static int Index(int u, int v)
        {
            var order = u + v;
            return order * (order + 1) / 2 + v;
        }

        private readonly record struct DerivativeNet(int DegreeU, int DegreeV, RoundedSplineControl[] Controls)
        {
            internal DerivativeNet Differentiate(bool alongU)
            {
                var degree = alongU ? DegreeU : DegreeV;
                if (degree == 0)
                    return new(0, 0, [default]);
                var u = alongU ? DegreeU - 1 : DegreeU;
                var v = alongU ? DegreeV : DegreeV - 1;
                var result = new RoundedSplineControl[(u + 1) * (v + 1)];
                var step = alongU ? DegreeV + 1 : 1;
                for (var i = 0; i <= u; i++)
                for (var j = 0; j <= v; j++)
                {
                    var index = i * (DegreeV + 1) + j;
                    var a = Controls[index];
                    var b = Controls[index + step];
                    result[i * (v + 1) + j] = new(b.X.TightSubtract(a.X).TightMultiply(degree),
                        b.Y.TightSubtract(a.Y).TightMultiply(degree), b.Z.TightSubtract(a.Z).TightMultiply(degree),
                        b.Weight.TightSubtract(a.Weight).TightMultiply(degree));
                }
                return new(u, v, result);
            }

            internal RoundedSplineControl Read(Interval u, Interval v)
            {
                var restricted = RestrictMeasureAxis(Controls, DegreeU, DegreeV, u, alongU: true);
                restricted = RestrictMeasureAxis(restricted, DegreeU, DegreeV, v, alongU: false);
                var hull = restricted[0];
                foreach (var control in restricted.AsSpan(1))
                    hull = new(hull.X.Hull(control.X), hull.Y.Hull(control.Y), hull.Z.Hull(control.Z), hull.Weight.Hull(control.Weight));
                return hull;
            }
        }
    }

    private static RoundedSplineControl[] RestrictMeasureAxis(RoundedSplineControl[] controls, int degreeU, int degreeV,
        Interval range, bool alongU)
    {
        var degree = alongU ? degreeU : degreeV;
        if (degree == 0 || range == new Interval(0, 1))
            return controls;
        var stride = alongU ? degreeV + 1 : 1;
        var lines = alongU ? degreeV + 1 : degreeU + 1;
        var right = ((Interval)range.High).TightSubtract(range.Low).TightDivide(((Interval)1).TightSubtract(range.Low));
        // The two splits also apply to a short continuation across an endpoint.
        // Fall back to the blossom if the intermediate chart is degenerate.
        if (!(range.Low < 1 && right.IsFinite))
        {
            Span<double> knots = stackalloc double[2 * (degree + 1)];
            knots[..(degree + 1)].Clear();
            knots[(degree + 1)..].Fill(1);
            return ExtractAxis(controls, degreeU + 1, degreeV + 1, 0, knots, range.Low, range.High, alongU);
        }
        var result = new RoundedSplineControl[controls.Length];
        Span<RoundedSplineControl> row = stackalloc RoundedSplineControl[degree + 1];
        for (var line = 0; line < lines; line++)
        {
            var start = alongU ? line : line * (degreeV + 1);
            for (var j = 0; j <= degree; j++)
                row[j] = controls[start + j * stride];
            if (range.Low != 0)
            {
                // The last element of every de Casteljau row is a coefficient
                // of the right piece, so it can be kept in place.
                for (var size = degree; size > 0; size--)
                    for (var j = 0; j < size; j++)
                        row[j] = RoundedSplineControl.Blend(row[j], row[j + 1], (Interval)range.Low);
            }
            result[start] = row[0];
            for (var i = 1; i <= degree; i++)
            {
                if (range.High != 1)
                {
                    for (var j = 0; j <= degree - i; j++)
                        row[j] = RoundedSplineControl.Blend(row[j], row[j + 1], right);
                    result[start + i * stride] = row[0];
                }
                else
                    result[start + i * stride] = row[i];
            }
        }
        return result;
    }
}
