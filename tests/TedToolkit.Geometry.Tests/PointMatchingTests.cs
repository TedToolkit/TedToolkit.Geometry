using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class PointMatchingTests
{
    /// <summary>Checks ordered matches and refusals through both the kernel and the portable Ops boundary.</summary>
    [Test]
    [Arguments("sparse")]
    [Arguments("no-budget")]
    [Arguments("translated")]
    [Arguments("translated-budget")]
    [Arguments("permuted")]
    [Arguments("duplicates")]
    [Arguments("invalid-tolerance")]
    [Arguments("different-length")]
    [Arguments("too-many")]
    [Arguments("nonfinite-point")]
    [Arguments("overflow")]
    [Arguments("overflow-competitor")]
    [Arguments("outside-tolerance")]
    [Arguments("empty")]
    [Arguments("threshold")]
    [Arguments("signed-zero")]
    public async Task Should_match_the_native_ordered_point_identity_decision(string name)
    {
        var native = await SolidCoreReference.ReadObservations("point_identity", "TEDTOOLKIT_POINT_IDENTITY_REFERENCE");
        var expected = native[name].Single();
        var (original, candidates, tolerance, budget) = CreateCase(name);
        Func<bool> matches = () => PointMatching.HasOrderedNearbyCorrespondence(original, candidates, tolerance, budget);
        var storedOriginal = Array.ConvertAll(original, p => new Coordinate2(p.X, p.Y));
        var storedCandidates = Array.ConvertAll(candidates, p => new Coordinate2(p.X, p.Y));
        Func<bool> matchesRecords = () => PointOperations.HasOrderedNearbyCorrespondence(storedOriginal, storedCandidates, tolerance, budget);
        foreach (var query in new[] { matches, matchesRecords })
        {
            if (expected >= 0)
                await Assert.That(query()).IsEqualTo(expected == 1);
            else if (name == "invalid-tolerance")
                await Assert.That(query).Throws<ArgumentOutOfRangeException>();
            else
                await Assert.That(query).Throws<ArgumentException>();
        }
    }

    private static (Point2d[] Original, Point2d[] Candidates, double Tolerance, int Budget) CreateCase(string name)
    {
        if (name is "sparse" or "no-budget" or "translated" or "translated-budget")
        {
            var translated = name is "translated" or "translated-budget";
            var old = Enumerable.Range(0, 20_000).Select(i => translated ? new Point2d(100_000 + i * .01, 100_000) : new(i, 0)).ToArray();
            var shifted = Array.ConvertAll(old, p => translated ? new Point2d(p.X + 1e-5, p.Y) : new(p.X, 1e-8));
            return (old, shifted, 1e-6, name switch { "sparse" => 100_000, "translated" => 20_000, "translated-budget" => 19_999, _ => 0 });
        }

        Point2d[] baseline = [default, new(2e-8, 0)];
        return name switch
        {
            "permuted" => (baseline, [baseline[1], baseline[0]], 1e-6, 100),
            "duplicates" => (baseline, [new(1e-8, 0), new(1e-8, 0)], 1e-6, 100),
            "invalid-tolerance" => (baseline, baseline, double.NaN, 100),
            "different-length" => (baseline, [baseline[0]], 1e-6, 100),
            "too-many" => (new Point2d[20_001], new Point2d[20_001], 1e-6, 100),
            "nonfinite-point" => ([new(double.PositiveInfinity, 0)], [default], 1e-6, 100),
            "overflow" => ([new(double.MaxValue, 0)], [new(-double.MaxValue, 0)], 1e-6, 100),
            "overflow-competitor" => ([default, new(-1.3e308, -1.3e308)], [new(6.5e307, 0), new(-1.3e308, -1.3e308)], 1, 100),
            "outside-tolerance" => ([default], [new(1, 0)], .1, 100),
            "empty" => ([], [], 1e-6, 0),
            "threshold" => ([default, new(4, 0)], [new(3, 0), new(4, 0)], 1, 100),
            "signed-zero" => ([default], [new(-0d, 0)], 1e-6, 1),
            _ => throw new ArgumentOutOfRangeException(nameof(name)),
        };
    }
}
