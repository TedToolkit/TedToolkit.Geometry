// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class RationalRimTests
{
    private static readonly ParameterInterval Unit = new(0, 1);
    private static readonly double[] LineKnots = [0, 0, 1, 1];
    private static readonly double[] QuadraticKnots = [0, 0, 0, 1, 1, 1];

    [Test]
    public async Task Should_match_packed_rims_and_certify_the_continuous_gap()
    {
        var a = Control(0);
        var b = Control(1);
        var c = Control(2);
        var straight = One(new(1, [a, c], LineKnots));
        var elevated = One(new(2, [a, b, c], QuadraticKnots));
        var bow = One(new(2, [a, Control(1, .1), c], QuadraticKnots));
        var offset = One(new(2, [Control(2, z: .00055), Control(1, z: .00055), Control(0, z: .00055)], QuadraticKnots));
        RationalRimPiece[] reversed = [new(new(.5, 1), new(1, [b, a], LineKnots)), new(new(0, .5), new(1, [c, b], LineKnots))];
        var packed = One(new(2, [a, Control(.5), b, Control(1.5), c], [0, 0, 0, .5, .5, 1, 1, 1]));
        foreach (var (key, other, reverseFirst, reverseSecond, tolerance, budget) in
                 new (string, RationalRimPiece[], bool, bool, double, int)[]
        {
            ("fitted-equal", straight, false, false, 1e-8, 200_000),
            ("fitted-both-reversed", straight, true, true, 1e-8, 200_000),
            ("fitted-elevated", elevated, false, false, 1e-8, 200_000),
            ("fitted-opposite-breaks", reversed, false, true, 1e-8, 200_000),
            ("fitted-reverse-first", reversed, true, false, 1e-8, 200_000),
            ("fitted-wrong-direction", reversed, false, false, 1e-8, 200_000),
            ("fitted-offset-pass", offset, false, true, .0006, 200_000),
            ("fitted-offset-refused", offset, false, true, .0005, 200_000),
            ("fitted-bow-refused", bow, false, false, .001, 200_000),
            ("fitted-bow-subdivides", bow, false, false, .06, 200_000),
            ("fitted-packed-breaks", packed, false, false, 1e-8, 200_000),
            ("fitted-depth-limit", straight, false, false, 1e-180, 200_000),
            ("fitted-early-budget", straight, false, false, 1e-8, 0),
            ("fitted-late-budget", straight, false, false, 1e-8, 80),
        })
        {
            var remaining = budget;
            var result = Read(() => RationalRimOperations.GetGapBound(straight, other, tolerance, ref remaining, reverseFirst, reverseSecond));
            await Compare(key, result, remaining);
            if (result.Code == 1)
            {
                var sampled = 0d;
                for (var i = 0; i <= 80; i++)
                {
                    var t = i / 80d;
                    var first = Evaluate(straight, reverseFirst ? 1 - t : t);
                    var second = Evaluate(other, reverseSecond ? 1 - t : t);
                    sampled = Math.Max(sampled, first.OffsetFrom(second).Length);
                }
                await Assert.That(result.Bound).IsGreaterThanOrEqualTo(sampled).Because(key);
                await Assert.That(result.Bound).IsLessThanOrEqualTo(tolerance).Because(key);
            }
        }
        var work = 200_000;
        var bound = RationalRimQueries.GetGapBound(straight, bow, .06, ref work)!.Value;
        await Assert.That(bound).IsGreaterThanOrEqualTo(.05);
        await Assert.That(bound).IsLessThan(.06);
    }

    [Test]
    public async Task Should_match_outward_rounded_native_knot_insertion_under_both_directions()
    {
        double[] knots = [0, 0, 0, 0, .5, 1, 1, 1, 1];
        double[] packedKnots = [0, 0, 0, 0, .5, .5, .5, 1, 1, 1, 1];
        var a = Control(0);
        var b = Control(1, 2, weight: .5);
        var c = Control(3, 4);
        var d = Control(5, 2, weight: .5);
        var e = Control(6);
        var left = Midpoint(b, c);
        var right = Midpoint(c, d);
        var fitted = One(new(3, [a, b, left, Midpoint(left, right), right, d, e], packedKnots));
        var native = new HomogeneousBSplineCurve(3, [a, b, c, d, e], knots);
        var shifted = new HomogeneousBSplineCurve(3, [a, b, Control(3, 4.01), d, e], knots);
        var discontinuous = new HomogeneousBSplineCurve(1, [a, b, d, e], [0, 0, .5, .5, 1, 1]);
        foreach (var (key, spline, reverseFitted, reverseSpline, tolerance, budget) in
                 new (string, HomogeneousBSplineCurve, bool, bool, double, int)[]
        {
            ("spline-insert", native, false, false, 1e-8, 200_000),
            ("spline-insert-reversed", native, true, true, 1e-8, 200_000),
            ("spline-wrong-direction", native, false, true, 1e-8, 200_000),
            ("spline-perturbed", shifted, false, false, .0001, 200_000),
            ("spline-insert-budget", native, false, false, 1e-8, 99),
            ("spline-discontinuous", discontinuous, false, false, .001, 1000),
        })
        {
            var remaining = budget;
            var result = Read(() => RationalRimOperations.GetGapBoundToSpline(fitted, spline, tolerance, ref remaining, reverseFitted, reverseSpline));
            await Compare(key, result, remaining);
            if (result.Code == 1)
            {
                var sampled = 0d;
                for (var i = 0; i <= 80; i++)
                {
                    var t = i / 80d;
                    sampled = Math.Max(sampled, Evaluate(fitted, reverseFitted ? 1 - t : t)
                        .OffsetFrom(spline.Evaluate(reverseSpline ? 1 - t : t)).Length);
                }
                await Assert.That(result.Bound).IsGreaterThanOrEqualTo(sampled).Because(key);
                await Assert.That(result.Bound).IsLessThanOrEqualTo(tolerance).Because(key);
            }
        }
    }

    [Test]
    public async Task Should_match_rejections_and_partial_work_debits()
    {
        var a = Control(0);
        var b = Control(2);
        var baseline = new HomogeneousBSplineCurve(1, [a, b], LineKnots);
        var one = One(baseline);
        foreach (var (key, malformed, tolerance) in new (string, RationalRimPiece[], double)[]
        {
            ("refuse-empty", [], 1e-8),
            ("refuse-gap", [new(new(0, .4), baseline), new(new(.6, 1), baseline)], 1e-8),
            ("refuse-overlap", [new(new(0, .6), baseline), new(new(.4, 1), baseline)], 1e-8),
            ("refuse-negative-weight", One(new(1, [a, Control(2, weight: -1)], LineKnots)), 1e-8),
            ("refuse-nonunit", One(new(1, [a, b], [1, 1, 2, 2])), 1e-8),
            ("refuse-unpacked", One(new(2, [a, a, a, a], [0, 0, 0, .5, 1, 1, 1])), 1e-8),
            ("refuse-zero-degree", One(new(0, [a], [0, 1])), 1e-8),
            ("refuse-overflow", One(new(1, [Control(double.MaxValue), Control(double.MaxValue)], LineKnots)), 1e-8),
            ("refuse-tolerance-nan", one, double.NaN),
            ("refuse-tolerance-high", one, 1.01),
        })
        {
            var remaining = 1000;
            var result = Read(() => RationalRimOperations.GetGapBound(malformed, one, tolerance, ref remaining));
            await Compare(key, result, remaining);
        }
    }

    [Test]
    public async Task Should_certify_rims_extracted_from_two_spline_charts()
    {
        var firstSurface = new BSplineSurface(1, 1, [new(0, 0, 0), new(0, 1, 0), new(2, 0, 0), new(2, 1, 0)], LineKnots, LineKnots);
        var secondSurface = new BSplineSurface(1, 1, [new(2, -2, 0), new(2, 0, 0), new(0, -2, 0), new(0, 0, 0)], LineKnots, LineKnots);
        var first = One(firstSurface.ExtractParameterLine(default, new(1, 0)));
        var second = One(secondSurface.ExtractParameterLine(new(0, 1), new(1, 1)));
        var budget = 100_000;
        var bound = RationalRimOperations.GetGapBound(first, second, 1e-8, ref budget, reverseSecond: true);
        await Assert.That(bound.HasValue).IsTrue();
        await Assert.That(bound!.Value).IsLessThan(1e-10);
    }

    private static HomogeneousPoint3d Control(double x, double y = 0, double z = 0, double weight = 1) => new(new(x, y, z), weight);

    private static HomogeneousPoint3d Midpoint(HomogeneousPoint3d a, HomogeneousPoint3d b) =>
        new(a.Numerator.Add(b.Numerator).Scale(.5), (a.Weight + b.Weight) * .5);

    private static RationalRimPiece[] One(HomogeneousBSplineCurve curve) => [new(Unit, curve)];

    private static Point3d Evaluate(RationalRimPiece[] pieces, double parameter)
    {
        var piece = pieces.First(p => p.Stations.Contains(parameter));
        return piece.Curve.Evaluate((parameter - piece.Stations.Min) / piece.Stations.Length);
    }

    private static (int Code, double Bound) Read(Func<double?> query)
    {
        try
        {
            return query() is { } bound ? (1, bound) : (0, 0);
        }
        catch (ArgumentException)
        {
            return (-1, 0);
        }
        catch (InvalidOperationException)
        {
            return (-2, 0);
        }
    }

    private static async Task Compare(string key, (int Code, double Bound) actual, int remaining)
    {
        var reference = await SolidCoreReference.ReadObservations("rational_rims", "TEDTOOLKIT_RATIONAL_RIMS_REFERENCE");
        var expected = reference[key];
        await Assert.That(actual.Code).IsEqualTo((int)expected[0]).Because(key);
        await Assert.That(remaining).IsEqualTo((int)expected[1]).Because(key);
        await Assert.That(actual.Bound).IsEqualTo(expected[2]).Within(Math.Max(1e-18, Math.Abs(expected[2]) * 1e-12)).Because(key);
    }
}
