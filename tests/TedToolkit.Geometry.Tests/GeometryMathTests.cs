// SPDX-FileCopyrightText: Copyright (c) 2026 the solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Covers the math/det.rs scalar boundary and the hyperbolic extrusion chart that needs log1p.

namespace TedToolkit.Geometry.Tests;

internal sealed class GeometryMathTests
{
    [Test]
    public async Task Should_retain_differences_below_the_spacing_at_one()
    {
        foreach (double value in new[] { double.Epsilon, Math.ScaleB(1, -55), -double.Epsilon, -Math.ScaleB(1, -55), 0d, -0d })
        {
            long expected = BitConverter.DoubleToInt64Bits(value);
            await Assert.That(BitConverter.DoubleToInt64Bits(GeometryMath.ExpMinusOne(value))).IsEqualTo(expected);
            await Assert.That(BitConverter.DoubleToInt64Bits(GeometryMath.LogOnePlus(value))).IsEqualTo(expected);
        }
        foreach (var (x, exp, log) in new[]
        {
            (-.49, -.38737360581558394, -.6733445532637656),
            (-.125, -.11750309741540459, -.13353139262452263),
            (.125, .13314845306682632, .11778303565638346),
            (.49, .6323162199553789, .3987761199573678),
        })
        {
            await Assert.That(GeometryMath.ExpMinusOne(x)).IsEqualTo(exp).Within(3e-16);
            await Assert.That(GeometryMath.LogOnePlus(x)).IsEqualTo(log).Within(3e-16);
        }
        await Assert.That(GeometryMath.ExpMinusOne(double.NegativeInfinity)).IsEqualTo(-1d);
        await Assert.That(double.IsPositiveInfinity(GeometryMath.ExpMinusOne(double.PositiveInfinity))).IsTrue();
        await Assert.That(double.IsNegativeInfinity(GeometryMath.LogOnePlus(-1))).IsTrue();
        await Assert.That(double.IsNaN(GeometryMath.LogOnePlus(Math.BitDecrement(-1)))).IsTrue();
        await Assert.That(double.IsPositiveInfinity(GeometryMath.LogOnePlus(double.PositiveInfinity))).IsTrue();
        await Assert.That(double.IsNaN(GeometryMath.ExpMinusOne(double.NaN))).IsTrue();
    }

    [Test]
    public async Task Should_preserve_base_and_integer_exponent_boundaries()
    {
        await Assert.That(GeometryMath.Log(8, 2)).IsEqualTo(3d).Within(1e-15);
        await Assert.That(double.IsPositiveInfinity(GeometryMath.Log(2, 1))).IsTrue();
        await Assert.That(double.IsNegativeInfinity(GeometryMath.Log(.5, 1))).IsTrue();
        await Assert.That(double.IsNaN(GeometryMath.Log(1, 1))).IsTrue();
        await Assert.That(BitConverter.DoubleToInt64Bits(GeometryMath.Log(2, 0))).IsEqualTo(long.MinValue);
        await Assert.That(GeometryMath.IntegerPower(-2, -3)).IsEqualTo(-.125d);
        await Assert.That(GeometryMath.IntegerPower(-2, 8)).IsEqualTo(256d);
        await Assert.That(GeometryMath.IntegerPower(-1, int.MinValue)).IsEqualTo(1d);
        await Assert.That(GeometryMath.IntegerPower(-1, int.MaxValue)).IsEqualTo(-1d);
        await Assert.That(GeometryMath.IntegerPower(double.NaN, 0)).IsEqualTo(1d);
        await Assert.That(double.IsNegativeInfinity(GeometryMath.IntegerPower(-0d, -3))).IsTrue();
        await Assert.That(BitConverter.DoubleToInt64Bits(GeometryMath.IntegerPower(double.NegativeInfinity, -3))).IsEqualTo(long.MinValue);
    }

    [Test]
    public async Task Should_match_the_standard_functions_used_by_geometry()
    {
        const double x = .25;
        var (sine, cosine) = Math.SinCos(x);
        (double Actual, double Expected)[] values =
        [
            (Math.Sin(x), .24740395925452294), (Math.Cos(x), .9689124217106447),
            (sine, .24740395925452294), (cosine, .9689124217106447), (Math.Tan(x), .25534192122103627),
            (Math.Asin(x), .25268025514207865), (Math.Acos(x), 1.318116071652818),
            (Math.Atan(x), .24497866312686414), (Math.Atan2(x, -.75), 2.819842099193151),
            (Math.Sinh(x), .2526123168081683), (Math.Cosh(x), 1.0314130998795732), (Math.Tanh(x), .24491866240370913),
            (Math.Asinh(x), .24746646154726346), (Math.Acosh(1.25), .6931471805599453), (Math.Atanh(x), .25541281188299536),
            (Math.Exp(x), 1.2840254166877414), (double.Exp2(x), 1.189207115002721), (Math.Log(x), -1.3862943611198906),
            (Math.Log2(x), -2), (Math.Log10(x), -.6020599913279624), (Math.Pow(1.25, -.75), .8458970107524513),
            (Math.Cbrt(x), .6299605249474365), (double.Hypot(x, -.75), .7905694150420949),
        ];
        foreach (var (actual, expected) in values)
            await Assert.That(actual).IsEqualTo(expected).Within(2e-15);
        foreach (double scale in new[] { 1e200, 1e-300 })
            await Assert.That(double.Hypot(3 * scale, 4 * scale) / scale).IsEqualTo(5d).Within(2e-15);
        await Assert.That(double.IsPositiveInfinity(double.Hypot(double.NaN, double.PositiveInfinity))).IsTrue();
        await Assert.That(Math.Atan2(-0d, -1)).IsEqualTo(-Math.PI);
        await Assert.That(double.IsNaN(Math.Acosh(.5))).IsTrue();
        await Assert.That(double.IsNaN(Math.Pow(-2, .5))).IsTrue();
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_recover_hyperbolic_extrusion_parameters_close_to_the_start(bool swap)
    {
        var profile = new Hyperbola3d(Frame3d.Identity, 2, 1, new(0, 2));
        var form = new LinearExtrusionSurface3d(profile, new(0, 0, 1)).ToMappedSplineForm(new(0, 0, 2, 1), swap);
        foreach (int power in new[] { -55, -75, -500 })
        {
            double t = Math.ScaleB(1, power);
            var uv = swap ? new Point2d(.25, t) : new Point2d(t, .25);
            var analytic = form.ToAnalyticParameters(uv);
            // On [0,2] the derivative at zero is sinh(1). The quadratic term is below one ulp at these t.
            await Assert.That(analytic.X / t).IsEqualTo(1.1752011936438014).Within(2e-15);
            await Assert.That(analytic.Y).IsEqualTo(.25);
            var back = form.ToSplineParameters(analytic);
            await Assert.That((swap ? back.Y : back.X) / t).IsEqualTo(1d).Within(2e-15);
        }
    }

    [Test]
    [Arguments(false, false)]
    [Arguments(false, true)]
    [Arguments(true, false)]
    [Arguments(true, true)]
    public async Task Should_keep_physical_distances_at_either_end_of_a_wide_hyperbolic_chart(bool upper, bool swap)
    {
        var domain = upper ? new ParameterInterval(-100, 0) : new ParameterInterval(0, 100);
        var profile = new Hyperbola3d(Frame3d.Identity, 2, 1, domain);
        var form = new LinearExtrusionSurface3d(profile, new(0, 0, 1)).ToMappedSplineForm(new(domain, new(0, 1)), swap);
        foreach (var (distance, expected) in new[] { (double.Epsilon, 2.5615848854780534e-304), (1e-18, 3.9674019924265664) })
        {
            var t = upper ? -distance : distance;
            var uv = swap ? new Point2d(.25, t) : new Point2d(t, .25);
            var analytic = form.ToAnalyticParameters(uv);
            await Assert.That(analytic.X / (upper ? -expected : expected)).IsEqualTo(1d).Within(3e-15);
            var back = form.ToSplineParameters(analytic);
            await Assert.That((swap ? back.Y : back.X) / t).IsEqualTo(1d).Within(1e-14);
        }
    }

    [Test]
    public async Task Should_invert_saved_native_parameters_on_a_trimmed_hyperbolic_extrusion()
    {
        var rows = (await CurvatureSampleReference.Read())["extrusion-hyperbolic-1"];
        var profile = new Hyperbola3d(Frame3d.Identity, 1.3, .65, new(-2, 2));
        var form = new LinearExtrusionSurface3d(profile, new(0, 0, 1)).ToMappedSplineForm(new(-.6, -.4, .9, 2), swapAxes: true);
        for (var i = 3; i < rows.Length; i += 9)
        {
            var analytic = form.ToAnalyticParameters(new(rows[i + 1], rows[i + 3]));
            await Assert.That(analytic.X).IsEqualTo(rows[i]).Within(2e-12);
            await Assert.That(analytic.Y).IsEqualTo(rows[i + 1]);
        }
    }
}
