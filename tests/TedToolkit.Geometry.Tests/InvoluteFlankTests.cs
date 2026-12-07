namespace TedToolkit.Geometry.Tests;

internal sealed class InvoluteFlankTests
{
    private static readonly InvoluteHubProfile Hub = new(1.5, 20, 30, 2.35, 14, 15.9, .15);
    private static double HubBaseRadius => 15 * Math.Cos(double.DegreesToRadians(30));

    [Test]
    public async Task Should_match_the_native_involute_function()
    {
        double[] angles = [-.7, 0, .125, double.DegreesToRadians(20), double.DegreesToRadians(50)];
        var values = angles.Select(InvoluteGeometry.EvaluateFunction).ToArray();
        await SplineSpaceTests.Match(values, (await ReadNative())["function"], "involute function");
        await Assert.That(values[1]).IsEqualTo(0);
        await Assert.That(values[3]).IsEqualTo(.014904).Within(1e-6);
    }

    [Test]
    [Arguments("rack-standard")]
    [Arguments("rack-undercut")]
    [Arguments("rack-shifted")]
    public async Task Should_evaluate_native_rack_cut_flank_points_and_enclose_the_curve(string key)
    {
        var native = (await ReadNative())[key];
        var flank = new RackInvoluteFlank(native[0], native[1], native[2], native[3]);
        for (var i = 4; i < native.Length; i += 3)
        {
            var point = flank.Evaluate(native[i]);
            await SplineSpaceTests.Match([point.X, point.Y], native[(i + 1)..(i + 3)], key);
            await Assert.That(flank.GetEvaluationError(native[i], point)).IsLessThan(1e-10);
        }
        var lower = native[^3];
        var upper = native[^6];
        await CheckStretch(lower, upper, flank.Evaluate, flank.GetEvaluationError, flank.GetDerivativeBounds(lower, upper));
    }

    [Test]
    [Arguments("hub-rounded")]
    [Arguments("hub-sharp")]
    [Arguments("hub-cusp")]
    public async Task Should_match_native_hub_dimensions_and_both_ends_of_the_flank(string key)
    {
        var profile = key switch
        {
            "hub-sharp" => Hub with { RootFilletRadius = 0 },
            "hub-cusp" => Hub with { MinorRadius = HubBaseRadius },
            _ => Hub,
        };
        await Assert.That(profile.TryGetGeometry(out var geometry, out var refusal)).IsTrue();
        await Assert.That(refusal).IsEqualTo(InvoluteHubRefusal.None);
        var flank = geometry.UpperFlank;
        var native = (await ReadNative())[key];
        await SplineSpaceTests.Match([geometry.PitchRadius, flank.BaseRadius, geometry.FormRadius,
            geometry.TipHalfAngle, geometry.RootCenterRadius, geometry.RootCenterAngle], native[..6], key);
        for (var i = 6; i < native.Length; i += 3)
        {
            // Recovering the unwound length from the native point can round past an endpoint.
            var length = Math.Clamp(native[i], flank.Domain.Min, flank.Domain.Max);
            var point = flank.Evaluate(length);
            await SplineSpaceTests.Match([point.X, point.Y], native[(i + 1)..(i + 3)], key);
            await Assert.That(flank.GetEvaluationError(length, point)).IsLessThan(1e-10);
        }
        var lower = flank.Domain.Min;
        var upper = lower + flank.Domain.Length / 64;
        await CheckStretch(lower, upper, flank.Evaluate, flank.GetEvaluationError, flank.GetDerivativeBounds(lower, upper));
        if (key == "hub-cusp")
        {
            await Assert.That(lower).IsEqualTo(0);
            var cusp = flank.GetDerivativeBounds(0, 0);
            await Assert.That(cusp.First.X.Low <= 0 && cusp.First.X.High >= 0 && cusp.First.Y.Low <= 0 && cusp.First.Y.High >= 0).IsTrue();
            await Assert.That(double.IsFinite(cusp.MaximumAcceleration)).IsTrue();
        }
        await Assert.That(() => flank.Evaluate(Math.BitDecrement(lower))).Throws<ArgumentOutOfRangeException>();
    }

    [Test]
    public async Task Should_refuse_the_same_invalid_hub_inputs_as_solidcore()
    {
        InvoluteHubProfile[] profiles = [Hub with { Module = double.NaN }, Hub with { ToothCount = 2 }, Hub with { PressureAngleDegrees = 1 },
            Hub with { PitchSpaceWidth = 0 }, Hub with { MinorRadius = double.PositiveInfinity }, Hub with { MajorRadius = 0 },
            Hub with { RootFilletRadius = -.1 }, Hub with { PitchSpaceWidth = 5 }, Hub with { MinorRadius = 12 }, Hub with { MajorRadius = 14.1 },
            Hub with { MinorRadius = HubBaseRadius, PitchSpaceWidth = 4 }, Hub with { PitchSpaceWidth = .1 }];
        var expected = (await ReadNative())["hub-refusals"];
        for (var i = 0; i < profiles.Length; i++)
        {
            await Assert.That(profiles[i].TryGetGeometry(out var geometry, out var refusal)).IsFalse();
            await Assert.That(geometry).IsEqualTo(default(InvoluteHubGeometry));
            await Assert.That(refusal).IsEqualTo((InvoluteHubRefusal)expected[i]);
        }
    }

    private static async Task CheckStretch(double lower, double upper, Func<double, Point2d> evaluate,
        Func<double, Point2d, double> getError, ToothDerivativeBounds bounds)
    {
        var a = evaluate(lower);
        var b = evaluate(upper);
        var chord = b.OffsetFrom(a);
        var width = upper - lower;
        var error = Math.Max(getError(lower, a), getError(upper, b));
        var chordError = ToothCurveBounds.GetChordError(Math.BitIncrement(width), a, b, error, bounds);
        await Assert.That(double.IsFinite(chordError)).IsTrue();
        await Assert.That(chordError).IsLessThan(.01);
        var step = width / 512;
        for (var i = 1; i < 64; i++)
        {
            var at = lower + width * i / 64;
            var before = evaluate(at - step);
            var point = evaluate(at);
            var after = evaluate(at + step);
            var forward = after.OffsetFrom(point);
            var backward = point.OffsetFrom(before);
            var first = after.OffsetFrom(before) * (1 / (2 * step));
            var second = (forward - backward) * (1 / (step * step));
            await Assert.That(Holds(bounds.First, first, 1e-6)).IsTrue().Because($"first derivative at {at}");
            await Assert.That(Holds(bounds.Second, second, 5e-5)).IsTrue().Because($"second derivative at {at}");
            var fraction = Math.Clamp(point.OffsetFrom(a).Dot(chord) / chord.LengthSquared, 0, 1);
            await Assert.That(point.DistanceTo(a.Along(chord, fraction))).IsLessThanOrEqualTo(chordError + 1e-12);
        }
    }

    private static bool Holds(RoundedVector3d bounds, Vector2d computed, double roundoff) =>
        bounds.X.Low - roundoff <= computed.X && computed.X <= bounds.X.High + roundoff &&
        bounds.Y.Low - roundoff <= computed.Y && computed.Y <= bounds.Y.High + roundoff;

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("involute_flanks", "TEDTOOLKIT_INVOLUTE_FLANKS_REFERENCE");
}
