namespace TedToolkit.Geometry.Tests;

internal sealed class RegularizedLeastSquaresTests
{
    [Test]
    [Arguments("column-space")]
    [Arguments("row-space")]
    [Arguments("duplicate-columns")]
    [Arguments("overdetermined")]
    [Arguments("rank-deficient")]
    [Arguments("tiny-pivot-above-floor")]
    public async Task Should_match_native_damped_fits_and_model_space_stationarity(string name)
    {
        var native = await PointSetTransformFitTests.ReadNative();
        (double[] Coefficients, int Columns, double[] Rhs, double Damping) data = name switch
        {
            "column-space" => ([1, 1, 1, 0, 0, 1], 2, [2, 1, 1], 1),
            "row-space" => ([1, 1, 0, 1, 0, 1], 3, [3, 3], 1),
            "duplicate-columns" => ([1, 1], 2, [6], 1),
            "overdetermined" => ([1, 1], 1, [2, 4], 1),
            "rank-deficient" => ([1, 2, -1, 2, 4, -2, 0, 0, 0], 3, [.5, -1.5, 2], .03125),
            _ => ([0], 1, [1], Math.BitIncrement(1e-18)),
        };
        var (coefficients, columns, rhs, damping) = data;
        var solution = new double[columns];
        await Assert.That(RegularizedLeastSquares.TrySolve(coefficients, columns, rhs, damping, solution)).IsTrue();
        await SplineSpaceTests.Match(solution, native[name], name);
        var gradient = new double[columns];
        for (var i = 0; i < rhs.Length; i++)
        {
            var row = coefficients.AsSpan(i * columns, columns);
            var residual = -rhs[i];
            for (var j = 0; j < columns; j++)
                residual += row[j] * solution[j];
            for (var j = 0; j < columns; j++)
                gradient[j] += row[j] * residual;
        }
        for (var j = 0; j < columns; j++)
            await Assert.That(Math.Abs(gradient[j] + damping * solution[j])).IsLessThan(1e-12);

        var overlapping = (double[])coefficients.Clone();
        await Assert.That(RegularizedLeastSquares.TrySolve(overlapping, columns, rhs, damping, overlapping)).IsTrue();
        await Assert.That(overlapping.AsSpan(0, columns).SequenceEqual(solution)).IsTrue();
    }

    [Test]
    public async Task Should_match_native_refusals_without_writing_a_partial_solution()
    {
        var native = await PointSetTransformFitTests.ReadNative();
        var result = new[] { 17d, 21d };
        await SplineSpaceTests.Match([
            Refuses([1], [double.NaN], 1, 1),
            Refuses([1], [1], 2, 1),
            Refuses([1], [1], 1, 0),
            Refuses([0], [1], 1, 1e-18),
            Refuses([1e200], [1], 1, 1),
            Refuses([], [], 1, 1),
            Refuses([1], [1], 769, 1),
        ], native["fit-system-refusals"], "native bounded solve refusals");
        await Assert.That(result.SequenceEqual(new[] { 17d, 21d })).IsTrue();
        double[] aliased = [2, 4];
        await Assert.That(RegularizedLeastSquares.TrySolve([1, 1], 1, aliased, 1, aliased)).IsTrue();
        await SplineSpaceTests.Match(aliased, [2, 4], "overlapping rhs and destination");

        int Refuses(ReadOnlySpan<double> a, ReadOnlySpan<double> rhs, int columns, double damping) =>
            RegularizedLeastSquares.TrySolve(a, columns, rhs, damping, result) ? 0 : 1;
    }
}
