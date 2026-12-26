using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using Attempt = TedToolkit.Geometry.Ops.RuledStripAttempt<double, string>;
using Outcome = TedToolkit.Geometry.Ops.RuledStripTargetResult<double, string>;

namespace TedToolkit.Geometry.Tests;

internal sealed class RuledStripTests
{
    private const string Folding = "fold";
    private const string Geometry = "geometry";
    private const double FoldLength = 11.547005383792516;
    private static readonly Coordinate3 X = new(1, 0, 0);

    [Test]
    public async Task Should_match_native_angle_limits_tolerance_and_finite_length_bisection()
    {
        var native = await ReadNative();
        // The archived d8b62e4 capture predates #31971. Its fourth input was π/2 − 1e−6.
        // Replay that input and the unchanged controls. The right-angle refusal in
        // slot 4 is superseded by the pin's explicit signed endpoints below.
        var expected = native["strip-parameters"];
        await SplineSpaceTests.Match([
            RuledStripOperations.GetRulingAngle(0) ?? double.NaN,
            RuledStripOperations.GetRulingAngle(Math.PI / 6) ?? double.NaN,
            RuledStripOperations.GetRulingAngle(-Math.PI / 3) ?? double.NaN,
            RuledStripOperations.GetRulingAngle(Math.PI / 2 - 1e-6) ?? double.NaN,
            Flag(RuledStripOperations.GetRulingAngle(double.NaN) is null),
            RuledStripOperations.GetFarEdgeTolerance(10, 5), RuledStripGeometry.MaximumRefinements,
            RuledStripGeometry.HalveLength(2000), RuledStripGeometry.BisectLength(7.8125, 15.625),
        ], [.. expected[..4], .. expected[5..^1]], "ruled strip parameters");
        await Assert.That(RuledStripOperations.GetRulingAngle(Math.PI / 2) ?? double.NaN).IsEqualTo(0d);
        await Assert.That(RuledStripOperations.GetRulingAngle(-Math.PI / 2) ?? double.NaN).IsEqualTo(Math.PI);
        var length = RuledStripGeometry.BisectLength(1e308, 1.6e308);
        await Assert.That(double.IsFinite(length)).IsTrue();
        await Assert.That(Math.Abs(length / expected[^1] - 1)).IsLessThan(1e-15);
    }

    [Test]
    public async Task Should_match_native_fold_sampling_and_the_circular_strip_axis_crossing()
    {
        var native = await ReadNative();
        var samples = new List<double>();
        var folded = RuledStripOperations.HasSampledFold(f => { samples.Add(f); return (X, X); });
        await SplineSpaceTests.Match([Tri(folded), .. samples], native["sample-parameters"], "fold sample order");
        var values = new List<double>();
        foreach (var length in new[] { 5d, 11.5, 11.6, 15 })
        {
            var radius = 10 - length * Math.Sin(Math.PI / 3);
            values.Add(Tri(RuledStripOperations.HasSampledFold(f => (Tangent(f, 10), Tangent(f, radius)))));
        }
        values.AddRange([
            Tri(RuledStripOperations.HasSampledFold(_ => null)),
            Tri(RuledStripOperations.HasSampledFold(_ => (X, new(double.NaN, 0, 0)))),
            Tri(RuledStripOperations.HasSampledFold(_ => (X, new(1e-9, 0, 0)))),
            Tri(RuledStripOperations.HasSampledFold(_ => (X, new(1.01e-9, 0, 0)))),
        ]);
        await SplineSpaceTests.Match(values.ToArray(), native["strip-folds"], "circular strip fold");
        await Assert.That(samples.Count).IsEqualTo(65);
        await Assert.That(samples[0]).IsEqualTo(0);
        await Assert.That(samples[^1]).IsEqualTo(1);
    }

    [Test]
    public async Task Should_match_native_tolerance_checks_and_the_unmeasured_gap_between_samples()
    {
        var native = await ReadNative();
        static (Coordinate3 Far, Coordinate3 End)? At(double f) => (new(f, f == .5 ? 1e-4 : 0, 0), new(f, 0, 0));
        await SplineSpaceTests.Match([
            Tri(RuledStripOperations.HasSampledDeviation(5e-5, At)),
            Tri(RuledStripOperations.HasSampledDeviation(2e-4, At)),
            Tri(RuledStripOperations.HasSampledDeviation(1e-4, At)),
            Tri(RuledStripOperations.HasSampledDeviation(1, _ => null)),
            Tri(RuledStripOperations.HasSampledDeviation(1, _ => (new(double.NaN, 0, 0), default))),
            Tri(RuledStripOperations.HasSampledDeviation(double.NaN, At)),
            Tri(RuledStripOperations.HasSampledDeviation(double.PositiveInfinity, At)),
            Tri(RuledStripOperations.HasSampledDeviation(-1, At)),
            Tri(RuledStripOperations.HasSampledDeviation(0, f => (new(f, 0, 0), new(f, 0, 0)))),
            Tri(RuledStripOperations.HasSampledDeviation(1e-5, f => (new(f, f == 1d / 128 ? 1 : 0, 0), new(f, 0, 0)))),
        ], native["strip-deviation"], "far-edge deviation");
        Coordinate3[] corners = [new(2, 1, 0), new(0, 1, 0), new(-2, 0, 0), new(1e-9, 0, 0)];
        await SplineSpaceTests.Match(corners.Select(step => Flag(RuledStripOperations.IsCutAway(step, X, 1e-9))).ToArray(),
            native["cut-away"], "corner cuts");
    }

    [Test]
    [Arguments("direct-cut", 2000d)]
    [Arguments("bisected-cut", 2000d)]
    [Arguments("past-fold", 2000d)]
    [Arguments("miss", 2000d)]
    [Arguments("always-folds", 2000d)]
    [Arguments("initial-failure", 10d)]
    [Arguments("failure-in-bracket", 32d)]
    public async Task Should_match_native_target_outcome_and_trial_lengths(string name, double reach)
    {
        var native = await ReadNative();
        var lengths = new List<double>();
        var classified = 0;
        var outcome = RuledStripOperations.FindTarget(reach, length =>
        {
            lengths.Add(length);
            return name switch
            {
                "direct-cut" => TryCut(length, FoldLength, 4),
                "bisected-cut" => TryCut(length, FoldLength, 10),
                "past-fold" => TryCut(length, FoldLength, 14),
                "miss" => TryCut(length, double.PositiveInfinity, 5000),
                "always-folds" => new Attempt.Failed(Folding),
                "initial-failure" => new Attempt.Failed(Geometry),
                _ => length >= 32 ? new Attempt.Failed(Folding) : length >= 22
                    ? new Attempt.Failed(Geometry) : TryCut(length, double.PositiveInfinity, 20.5),
            };
        }, failure => { classified++; return failure == Folding; });
        (double code, double value) = outcome switch
        {
            Outcome.Cut cut => (0, cut.Value),
            Outcome.Missed => (1, -1),
            Outcome.Folded => (2, -1),
            Outcome.Failed { Error: Geometry } => (3, -1),
            _ => throw new InvalidOperationException("Unexpected target outcome."),
        };
        await SplineSpaceTests.Match([code, value, lengths.Count, classified, .. lengths], native[name], name);
        if (name == "always-folds")
            await Assert.That(lengths.Count).IsEqualTo(RuledStripOperations.MaximumHalvingAttempts);
        if (name == "failure-in-bracket")
            await Assert.That(classified).IsEqualTo(1);
    }

    private static Attempt TryCut(double length, double fold, double target) =>
        length >= fold ? new Attempt.Failed(Folding) : length >= target ? new Attempt.Cut(target) : new Attempt.Miss();

    private static Coordinate3 Tangent(double f, double scale)
    {
        var (sin, cos) = Math.SinCos(f * (Math.PI / 2));
        return new(-sin * scale, cos * scale, 0);
    }

    private static double Flag(bool value) => value ? 1 : 0;
    private static double Tri(bool? value) => value is { } result ? Flag(result) : -1;
    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("ruled_strip", "TEDTOOLKIT_RULED_STRIP_REFERENCE");
}
