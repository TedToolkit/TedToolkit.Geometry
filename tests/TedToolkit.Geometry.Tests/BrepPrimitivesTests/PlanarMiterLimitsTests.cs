// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed partial class PlanarMiterLimitsTests
{
    [Test]
    [Arguments("turn-0.5", .5, 0d)]
    [Arguments("turn-1", 1d, 0d)]
    [Arguments("turn-1.2", 1.2, 0d)]
    [Arguments("turn-2.5", 2.5, 0d)]
    [Arguments("turn-10", 10d, 0d)]
    [Arguments("turn-30", 30d, 0d)]
    [Arguments("turn-41", 41d, 0d)]
    [Arguments("turn-42", 42d, 0d)]
    [Arguments("turn-shifted", 12d, 3d)]
    public async Task Should_match_the_hairpin_and_finite_miter_limits(string key, double angleFromReturning, double profileShift)
    {
        var angle = double.DegreesToRadians(angleFromReturning);
        var center = new Point3d(10, 0, 0);
        var path = Lines(default, center, new(10 - 10 * Math.Cos(angle), 10 * Math.Sin(angle), 0));
        await CompareToRust(key, Profile(1, profileShift), path, 1e-3, SweepEndCaps.Both, 20 * Math.PI);
    }

    [Test]
    [Arguments("closed-thin", .1)]
    [Arguments("closed-valid", 10d)]
    public async Task Should_check_the_seam_corner_in_a_closed_path(string key, double height)
    {
        var path = Lines(default, new(10, 0, 0), new(10, height, 0), default);
        var length = 10 + height + double.Hypot(10, height);
        await CompareToRust(key, Profile(.01), path, 1e-3, SweepEndCaps.None, length * Math.PI * .0001);
    }

    [Test]
    [Arguments("small-refused", .0006)]
    [Arguments("small-valid", .005)]
    public async Task Should_scale_the_miter_reference_step_with_the_profile(string key, double radius)
    {
        var circle = new Circle3d(Frame3d.Identity, radius).ToBSplineCurve();
        var path = Lines(default, new(1, 0, 0), new(1, 1, 0));
        await CompareToRust(key, circle, path, 1e-3, SweepEndCaps.Both, 2 * Math.PI * radius * radius);
    }

    [Test]
    [Arguments("shallow-0.001", .001)]
    [Arguments("shallow-0.1", .1)]
    [Arguments("shallow-1", 1d)]
    [Arguments("shallow-3", 3d)]
    public async Task Should_only_join_a_shallow_untrimmed_turn_within_tolerance(string key, double turn)
    {
        var angle = double.DegreesToRadians(turn);
        var path = Lines(default, new(10, 0, 0), new(10 + 10 * Math.Cos(angle), 10 * Math.Sin(angle), 0));
        await CompareToRust(key, Profile(1), path, 1e-3, SweepEndCaps.Both, 20 * Math.PI);
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_match_refusal_of_the_recorded_mixed_curve_corners(bool arcFirst)
    {
        var circle = new Circle3d(Frame3d.Identity.Translate(new(0, 10, 0)), 10);
        var arc = new CircularArc3d(circle, 1.5 * Math.PI, Math.Tau).ToBSplineCurve();
        var path = arcFirst ? new[] { arc, SweepBrepReference.Line(new(10, 10, 0), new(20, 10, 0)) } :
            [SweepBrepReference.Line(new(0, -10, 0), default), arc];
        var native = await Observations();
        await Assert.That(native[arcFirst ? "arc-line" : "line-arc"].Single()).IsEqualTo(2);
        await Assert.That(() => BrepPrimitives.CreateSweepAlongPlanarPath([Profile(.5)], path, tolerance: 1e-4))
            .Throws<ArithmeticException>();
    }

    [Test]
    [Arguments("extend-open", false)]
    [Arguments("extend-closed", true)]
    [Arguments("extend-periodic", true)]
    [Arguments("extend-curved", false)]
    public async Task Should_match_g1_path_extensions_at_joins_and_seams(string key, bool closed)
    {
        BSplineCurve[] path = key switch
        {
            "extend-open" => Lines(default, new(1, 0, 0), new(2, 0, 0), new(2, 2, 0)),
            "extend-closed" => Lines(default, new(1, 0, 0), new(1, 1, 0), default),
            "extend-periodic" => Lines(default, new(1, 0, 0), new(1, 1, 0), new(-1, 1, 0), new(-1, 0, 0), default),
            _ => [new(2, [default, new(2, 0, 0), new(2, 2, 0)], [0, 0, 0, 1, 1, 1]),
                SweepBrepReference.Line(new(2, 2, 0), new(4, 2, 0))],
        };
        var curves = BrepPrimitives.ExtendPlanarSweepPath(path, closed, .5);
        var expected = (await Observations())[key];
        await Assert.That(curves.Length).IsEqualTo((int)expected[0]);
        for (var i = 0; i < curves.Length; i++)
        {
            var from = curves[i];
            var original = path[i];
            await ClosePoint(from.Evaluate(from.DomainStart), expected, 1 + 6 * i);
            await ClosePoint(from.Evaluate(from.DomainEnd), expected, 4 + 6 * i);
            foreach (var t in new[] { original.DomainStart, double.Lerp(original.DomainStart, original.DomainEnd, .5), original.DomainEnd })
                await Assert.That(from.Evaluate(t).OffsetFrom(original.Evaluate(t)).Length).IsLessThanOrEqualTo(1e-10);
        }
    }

    private static BSplineCurve[] Lines(params Point3d[] points)
    {
        var result = new BSplineCurve[points.Length - 1];
        for (var i = 0; i < result.Length; i++)
            result[i] = SweepBrepReference.Line(points[i], points[i + 1]);
        return result;
    }

    private static BSplineCurve Profile(double radius, double centerY = 0)
    {
        if (!Frame3d.TryCreate(new(0, centerY, 0), new(0, 1, 0), new(0, 0, 1), out var frame))
            throw new InvalidOperationException("Could not create the YZ profile frame.");
        return new Circle3d(frame, radius).ToBSplineCurve();
    }

    private static Task<IReadOnlyDictionary<string, double[]>> Observations() =>
        SolidCoreReference.ReadObservations("planar_miter_limits", "TEDTOOLKIT_PLANAR_MITER_LIMITS_REFERENCE");

    private static async Task ClosePoint(Point3d actual, double[] values, int offset)
    {
        var expected = new Point3d(values[offset], values[offset + 1], values[offset + 2]);
        await Assert.That(actual.OffsetFrom(expected).Length).IsLessThanOrEqualTo(1e-10);
    }

    private static async Task CompareToRust(string key, BSplineCurve profile, BSplineCurve[] path, double tolerance,
        SweepEndCaps caps, double exactVolume)
    {
        var expected = (await Observations())[key];
        var run = () => BrepPrimitives.CreateSweepAlongPlanarPath([profile], path, caps: caps, tolerance: tolerance);
        switch (expected[0])
        {
            case 0:
                var body = run();
                await Assert.That(body.Faces.Length).IsEqualTo((int)expected[1]);
                await Assert.That(body.Edges.Length).IsEqualTo((int)expected[2]);
                await Assert.That(body.Vertices.Length).IsEqualTo((int)expected[3]);
                await Assert.That(body.IsManifoldSolid).IsEqualTo(expected[4] == 1);
                var volume = body.GetVolume(1e-8);
                await Assert.That(Math.Abs(volume / expected[5] - 1)).IsLessThanOrEqualTo(1e-5).Because(key);
                await Assert.That(Math.Abs(volume / exactVolume - 1)).IsLessThanOrEqualTo(1e-5).Because(key);
                break;
            case 1:
                var reversal = await Assert.That(run).Throws<ArgumentException>();
                await Assert.That(reversal?.Message).Contains("turns back");
                break;
            case 2:
                var open = await Assert.That(run).Throws<ArithmeticException>();
                await Assert.That(open?.Message).Contains("does not close");
                break;
            case 3:
                var side = await Assert.That(run).Throws<InvalidOperationException>();
                await Assert.That(side?.Message).Contains("reference point");
                break;
            default:
                throw new InvalidDataException($"Unmapped Rust refusal for {key}.");
        }
    }
}
