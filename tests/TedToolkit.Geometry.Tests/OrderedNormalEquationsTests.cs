namespace TedToolkit.Geometry.Tests;

internal sealed class OrderedNormalEquationsTests
{
    [Test]
    public async Task Should_reuse_a_band_factor_and_write_an_overlapping_solution()
    {
        var native = await ReadNative();
        var matrix = new OrderedBandMatrix(8, 1);
        for (var row = 0; row < matrix.Order; row++)
        {
            matrix.Add(row, row, 4);
            if (row + 1 < matrix.Order)
                matrix.Add(row, row + 1, -1);
        }
        matrix.Add(4, 3, 99);
        matrix.Add(0, 2, 99);
        var factor = matrix.Factor();
        await Assert.That(factor).IsNotNull();
        double[] rhs = [2, 4, 6, 8, 10, 12, 14, 25];
        double[] values = [.. rhs, 127];
        await Assert.That(factor!.Solve(values.AsSpan(0, 8), values)).IsEqualTo(OrderedSolveStatus.Success);
        await SplineSpaceTests.Match(values[..8], native["band"], "banded solve");
        await SplineSpaceTests.Match(values[..8], [1, 2, 3, 4, 5, 6, 7, 8], "analytic tridiagonal solution");
        await Assert.That(values[8]).IsEqualTo(127);

        matrix.Add(0, 0, -10);
        await Assert.That(matrix.Factor()).IsNull();
        var secondRhs = rhs.Select(x => -2 * x).ToArray();
        await Assert.That(factor.Solve(secondRhs, values)).IsEqualTo(OrderedSolveStatus.Success);
        await SplineSpaceTests.Match(values[..8], native["band-reuse"], "reused immutable factor");
    }

    [Test]
    [Arguments(1, "normal-narrow")]
    [Arguments(2, "normal-dense-threshold")]
    public async Task Should_match_narrow_and_dense_storage_at_the_bandwidth_cutoff(int bandwidth, string key)
    {
        var native = await ReadNative();
        var matrix = new OrderedNormalEquations(8, bandwidth);
        for (var row = 0; row < matrix.Order; row++)
        for (var column = 0; column < matrix.Order; column++)
            matrix.Add(row, column, Math.Abs(row - column) switch { 0 => 4, 1 => -1, _ => 0 });
        var values = new double[8];
        await Assert.That(matrix.Solve([2, 4, 6, 8, 10, 12, 14, 25], values)).IsEqualTo(OrderedSolveStatus.Success);
        await SplineSpaceTests.Match(values, native[key], key);
        await SplineSpaceTests.Match(values, [1, 2, 3, 4, 5, 6, 7, 8], "analytic tridiagonal solution");

        await Assert.That(matrix.Solve([double.NaN, 4, 6, 8, 10, 12, 14, 25], values))
            .IsEqualTo(bandwidth == 1 ? OrderedSolveStatus.BandNonFinite : OrderedSolveStatus.DenseNonFinite);
        await SplineSpaceTests.Match(values, native[key], "failed solve leaves the destination intact");
    }

    [Test]
    [Arguments("schur", false, false, 1)]
    [Arguments("promoted", true, false, 3)]
    [Arguments("cancelled", true, true, 3)]
    public async Task Should_eliminate_patch_interiors_and_promote_structural_couplings(string key, bool cross, bool cancel, int shared)
    {
        var native = await ReadNative();
        int?[] owners = [9, 9, null, 2, 2];
        var matrix = OrderedNormalEquations.CreateBlocks(owners);
        Array.Clear(owners);
        for (var row = 0; row < matrix.Order; row++)
        for (var column = 0; column < matrix.Order; column++)
        {
            var coupled = cross && (row, column) is (1, 3) or (3, 1);
            var value = Math.Abs(row - column) switch { 0 => 4, 1 => -1, _ when coupled => .25, _ => 0 };
            matrix.Add(row, column, value);
            if (coupled && cancel)
                matrix.Add(row, column, -.25);
        }
        double[] rhs = cross && !cancel ? [6, -8.75, 1, 12, -7] : [6, -9.5, 1, 12.5, -7];
        var solution = new double[rhs.Length];
        await Assert.That(matrix.Solve(rhs, solution, out var count)).IsEqualTo(OrderedSolveStatus.Success);
        await Assert.That(count).IsEqualTo(shared);
        await SplineSpaceTests.Match(solution, native[key], key);
        await SplineSpaceTests.Match(solution, [1, -2, .5, 3, -1], "analytic block solution");

        await Assert.That(matrix.Solve(rhs, rhs, out count)).IsEqualTo(OrderedSolveStatus.Success);
        await Assert.That(count).IsEqualTo(shared);
        await Assert.That(solution.SequenceEqual(rhs)).IsTrue();
    }

    [Test]
    public async Task Should_solve_systems_with_only_local_or_only_shared_coordinates()
    {
        var native = await ReadNative();
        var separate = OrderedNormalEquations.CreateBlocks([4, 17999, 4]);
        Add(separate, [(0, 0, 6), (1, 1, 4), (2, 2, 3), (0, 2, 1), (2, 0, 1)]);
        var solution = new double[3];
        await Assert.That(separate.Solve([8, -8, 7], solution, out var count)).IsEqualTo(OrderedSolveStatus.Success);
        await Assert.That(count).IsEqualTo(0);
        await SplineSpaceTests.Match(solution, native["no-shared"], "only local coordinates");

        var shared = OrderedNormalEquations.CreateBlocks([null, null]);
        Add(shared, [(0, 0, 5), (1, 1, 4), (0, 1, -1), (1, 0, -1)]);
        await Assert.That(shared.Solve([3, 7], solution, out count)).IsEqualTo(OrderedSolveStatus.Success);
        await Assert.That(count).IsEqualTo(2);
        await SplineSpaceTests.Match(solution[..2], native["all-shared"], "only shared coordinates");

        await Assert.That(new OrderedBandMatrix(0, 0).Solve([], [])).IsEqualTo(OrderedSolveStatus.Success);
        await Assert.That(new OrderedNormalEquations(0, 0).Solve([], [])).IsEqualTo(OrderedSolveStatus.Success);
        await Assert.That(OrderedNormalEquations.CreateBlocks([]).Solve([], [], out count)).IsEqualTo(OrderedSolveStatus.Success);
        await Assert.That(count).IsEqualTo(0);
        foreach (var key in new[] { "empty-band", "empty-dense", "empty-blocks" })
            await Assert.That(native[key].Length).IsEqualTo(0);
    }

    [Test]
    public async Task Should_report_shapes_pivot_failures_limits_and_nonfinite_reconstruction()
    {
        var native = await ReadNative();
        await Assert.That(native["refusals"].All(value => value == 1)).IsTrue();
        await Assert.That(() => new OrderedBandMatrix(OrderedNormalEquations.MaximumOrder + 1, 0)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => new OrderedBandMatrix(1, int.MaxValue)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => OrderedNormalEquations.CreateBlocks([18000])).Throws<ArgumentOutOfRangeException>();
        var malformed = OrderedNormalEquations.CreateBlocks([null]);
        await Assert.That(() => malformed.Add(-1, 0, 1)).Throws<ArgumentOutOfRangeException>();
        malformed.Add(0, 0, 4);
        var solution = new double[2];
        await Assert.That(malformed.Solve([4], solution)).IsEqualTo(OrderedSolveStatus.Success);
        await Assert.That(solution[0]).IsEqualTo(1);

        var band = new OrderedBandMatrix(1, 0);
        await Assert.That(band.Solve([0], solution)).IsEqualTo(OrderedSolveStatus.BandSingular);
        await Assert.That(new OrderedNormalEquations(2, 1).Solve([0, 0], solution)).IsEqualTo(OrderedSolveStatus.DenseSingular);
        band.Add(0, 0, 1);
        await Assert.That(band.Solve([], solution)).IsEqualTo(OrderedSolveStatus.InvalidShape);
        await Assert.That(band.Solve([double.NaN], solution)).IsEqualTo(OrderedSolveStatus.BandNonFinite);
        var dense = new OrderedNormalEquations(1, 1);
        dense.Add(0, 0, 1);
        await Assert.That(dense.Solve([double.NaN], solution)).IsEqualTo(OrderedSolveStatus.DenseNonFinite);

        var required = OrderedNormalEquations.MaximumSharedUnknowns + 1;
        var limited = OrderedNormalEquations.CreateBlocks(new int?[required]);
        await Assert.That(limited.Solve(new double[required], new double[required], out var count)).IsEqualTo(OrderedSolveStatus.SharedLimit);
        await Assert.That(count).IsEqualTo(required);
        var overflow = OrderedNormalEquations.CreateBlocks([0, null]);
        Add(overflow, [(0, 0, 1e-300), (0, 1, 1e-160), (1, 0, 1e-160), (1, 1, 1)]);
        await Assert.That(overflow.Solve([0, 1e200], solution)).IsEqualTo(OrderedSolveStatus.BlockNonFinite);
        await Assert.That(solution.SequenceEqual([1d, 0d])).IsTrue();
    }

    private static void Add(OrderedNormalEquations matrix, (int Row, int Column, double Value)[] entries)
    {
        foreach (var (row, column, value) in entries)
            matrix.Add(row, column, value);
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("ordered_normal", "TEDTOOLKIT_ORDERED_NORMAL_REFERENCE");
}
