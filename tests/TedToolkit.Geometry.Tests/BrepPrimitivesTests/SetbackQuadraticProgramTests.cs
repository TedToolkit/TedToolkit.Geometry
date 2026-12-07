namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

public sealed class SetbackQuadraticProgramTests
{
    [Test]
    [Arguments("coupled", false)]
    [Arguments("coupled", true)]
    [Arguments("drop", false)]
    [Arguments("drop", true)]
    [Arguments("contradiction", false)]
    [Arguments("contradiction", true)]
    [Arguments("undetermined", false)]
    [Arguments("undetermined", true)]
    [Arguments("semidefinite", false)]
    [Arguments("semidefinite", true)]
    [Arguments("dot-bound", false)]
    [Arguments("dot-bound", true)]
    [Arguments("ties", false)]
    [Arguments("ties", true)]
    [Arguments("empty-order", false)]
    [Arguments("empty-order", true)]
    public async Task Should_match_the_pinned_dual_solver_with_stored_and_sparse_rows(string name, bool accountForRounding)
    {
        var (hessian, linear, rows, bounds) = ReadProgram(name);
        var tolerance = name == "dot-bound" ? 0d : 1e-13;
        var mode = accountForRounding ? "rounded" : "raw";
        var observations = await ReadNative();

        var stored = SetbackQuadraticProgram.Solve(hessian, linear, rows, bounds, tolerance, accountForRounding, out var storedWork);
        await CheckResult(stored, storedWork, observations[$"{name}-{mode}"]);
        var source = new SparseConstraints(rows, bounds);
        var sparse = SetbackQuadraticProgram.Solve(hessian, linear, source, tolerance, accountForRounding, out var sparseWork);
        await CheckResult(sparse, sparseWork, observations[$"{name}-sparse-{mode}"]);

        if (stored.Solution is { } solution)
        {
            for (var i = 0; i < rows.RowCount; i++)
            {
                var slack = SetbackQuadraticProgram.GetSlack(rows.GetRowSpan(i), bounds[i], solution, accountForRounding);
                await Assert.That(slack).IsGreaterThanOrEqualTo(-tolerance);
            }
        }
        if (name == "dot-bound")
            await Assert.That(stored.Solution![0]).IsEqualTo(accountForRounding ? 1d : Math.BitIncrement(1d));
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_select_stable_slots_across_two_thousand_row_blocks(bool accountForRounding)
    {
        var observations = await ReadNative();
        var source = new BlockConstraints();
        var result = SetbackQuadraticProgram.Solve(new(2, 2, [1, 0, 0, 1]), [0, 0], source, 1e-13, accountForRounding,
            out var work);
        await CheckResult(result, work, observations[accountForRounding ? "blocks-rounded" : "blocks-raw"]);

        var firstBlock = Enumerable.Range(0, 2000).Select(i => 2 * i);
        var secondBlock = Enumerable.Range(0, 2000).Select(i => 4002 + 2 * i);
        await Assert.That(source.Scans.Count).IsEqualTo(3);
        await Assert.That(source.Scans[0].Length).IsEqualTo(0);
        await Assert.That(source.Scans[1].SequenceEqual(firstBlock)).IsTrue();
        await Assert.That(source.Scans[2].SequenceEqual(firstBlock.Concat(secondBlock))).IsTrue();
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("setback_qp", "TEDTOOLKIT_SETBACK_QP_REFERENCE");

    private static async Task CheckResult(SetbackQuadraticResult result, SetbackQuadraticWork work, double[] expected)
    {
        await Assert.That(result.Status).IsEqualTo((SetbackQuadraticStatus)expected[0]);
        await Assert.That(work.Materializations).IsEqualTo((long)expected[1]);
        await Assert.That(work.PeakRowsHeld).IsEqualTo((int)expected[2]);
        await Assert.That(work.Steps).IsEqualTo((long)expected[3]);
        if (result.Status != SetbackQuadraticStatus.Solved)
        {
            await Assert.That(result.Solution).IsNull();
            return;
        }
        var solution = result.Solution!;
        await Assert.That(solution.Length).IsEqualTo(expected.Length - 4);
        for (var i = 0; i < solution.Length; i++)
            await Assert.That(solution[i]).IsEqualTo(expected[i + 4]).Within(2e-14);
    }

    private static (DenseMatrix Hessian, double[] Linear, DenseMatrix Rows, double[] Bounds) ReadProgram(string name) => name switch
    {
        "coupled" => (new(2, 2, [4, 1, 1, 2]), [-3, 1], new(0, 2), []),
        "drop" => (new(3, 3, [1, 0, 0, 0, 1, 0, 0, 0, 1]), [0, 0, 0], new(3, 3, [4, 4, 0, 0, 0, 3, 1, 0, 0]), [4, 3, 2]),
        "contradiction" => (new(1, 1, [1]), [0], new(2, 1, [1, -1]), [1, 0]),
        "undetermined" => (new(1, 1, [1]), [0], new(2, 1, [1, -1]), [1, -1 + 1e-12]),
        "semidefinite" => (new(2, 2, [1, 1, 1, 1]), [0, 0], new(0, 2), []),
        "dot-bound" => (new(1, 1, [1]), [-1], new(1, 1, [1]), [Math.BitIncrement(1d)]),
        "ties" => (new(1, 1, [1]), [0], new(4, 1, [1, 1, 1, 1]), [1, 1, 1, 1]),
        "empty-order" => (new(0, 0), [], new(1, 0), [1]),
        _ => throw new ArgumentOutOfRangeException(nameof(name)),
    };

    private sealed class SparseConstraints(DenseMatrix rows, double[] bounds) : SetbackConstraintSource(bounds.Length * 2)
    {
        internal override bool TryRead(int slot, Span<double> coefficients, out double lowerBound)
        {
            lowerBound = 0;
            if (slot % 2 != 0)
                return false;
            rows.GetRowSpan(slot / 2).CopyTo(coefficients);
            lowerBound = bounds[slot / 2];
            return true;
        }
    }

    private sealed class BlockConstraints() : SetbackConstraintSource(8002)
    {
        private long _materializations;
        internal override long Materializations => _materializations;
        internal List<int[]> Scans { get; } = [];

        internal override bool TryRead(int slot, Span<double> coefficients, out double lowerBound)
        {
            _materializations++;
            lowerBound = 0;
            if (slot % 2 != 0)
                return false;
            var firstBlock = slot < 4002;
            coefficients[0] = firstBlock ? 1 : -1;
            coefficients[1] = firstBlock ? 0 : 1;
            lowerBound = firstBlock ? 1 : 0;
            return true;
        }

        internal override void FindViolations(ReadOnlySpan<double> solution, double tolerance, ReadOnlySpan<bool> selected,
            bool accountForRounding, Span<double> scratch, List<(double Slack, int Slot)> violations)
        {
            var slots = new List<int>();
            for (var i = 0; i < selected.Length; i++)
                if (selected[i])
                    slots.Add(i);
            Scans.Add(slots.ToArray());
            base.FindViolations(solution, tolerance, selected, accountForRounding, scratch, violations);
        }
    }
}
