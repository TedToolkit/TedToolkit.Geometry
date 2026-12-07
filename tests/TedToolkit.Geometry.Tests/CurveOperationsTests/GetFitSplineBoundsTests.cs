using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class GetFitSplineBoundsTests
{
    private static readonly CubicFitSpan First = new(default, new(1, 2, 0), new(2, 2, 0), new(3, 0, 0));
    private static readonly CubicFitSpan Second = new(new(3, 0, 0), new(4, 0, -3), new(5, 0, -1), new(6, 0, 0));

    /// <summary>Checks the deviation of merged observations and the bulge of each cubic over its chord.</summary>
    [Test]
    [Arguments("single")]
    [Arguments("joined")]
    [Arguments("straight")]
    public async Task Should_match_solidcore_bounds_for_fitted_cubic_chains(string name)
    {
        CubicFitSpan[] pieces = name switch
        {
            "joined" => [First, Second],
            "straight" => [new(default, new(1, 0, 0), new(2, 0, 0), new(3, 0, 0))],
            _ => [First],
        };
        FitPointObservation[] observations = name == "joined" ? [new(0, new(0, 0, .25)), new(1, new(3, .5, 0)), new(2, new(6, 0, 0))] : [];
        var native = (await ReadNative())[$"fit-{name}"];
        var bounds = CurveOperations.GetFitSplineBounds(pieces, observations);

        await Assert.That(bounds.Deviation).IsEqualTo(native[0]).Within(2e-14);
        await Assert.That(bounds.Bulge).IsEqualTo(native[1]).Within(2e-14);
        if (name == "joined")
            await Assert.That(bounds.Deviation).IsGreaterThanOrEqualTo(.5);
        else
            await Assert.That(bounds.Deviation).IsEqualTo(0);
    }

    /// <summary>Checks rejection of a broken chain, missing index, empty input, and an out-of-range coordinate.</summary>
    [Test]
    public async Task Should_refuse_invalid_fit_data()
    {
        await Assert.That((await ReadNative())["fit-invalid"].All(value => value == 1)).IsTrue();
        Action empty = () => CurveOperations.GetFitSplineBounds([]);
        Action disconnected = () => CurveOperations.GetFitSplineBounds([First, First]);
        Action unknownPoint = () => CurveOperations.GetFitSplineBounds([First], [new(2, default)]);
        Action overLimit = () => CurveOperations.GetFitSplineBounds([First with { FirstControl = new(0, 1e9 + 1, 0) }]);
        await Assert.That(empty).Throws<ArgumentOutOfRangeException>();
        await Assert.That(disconnected).Throws<ArgumentException>();
        await Assert.That(unknownPoint).Throws<ArgumentException>();
        await Assert.That(overLimit).Throws<ArgumentException>();
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("geometric_queries", "TEDTOOLKIT_GEOMETRIC_QUERIES_REFERENCE");
}
