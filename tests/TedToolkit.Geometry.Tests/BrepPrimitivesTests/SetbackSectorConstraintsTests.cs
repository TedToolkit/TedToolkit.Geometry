namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

public sealed class SetbackSectorConstraintsTests
{
    private static readonly Vector3d Vertical = new(0, 0, 1);

    [Test]
    public async Task Should_preserve_the_particular_solution_and_reordered_free_directions()
    {
        var expected = (await ReadNative())["substitution"];
        BernsteinTensor[] fixedTerms = [Constant(1, 0, 1), Constant(0, 2, -2), Constant(0, 0, 4)];
        BernsteinTensor[][] heights =
        [
            [Constant(0, 0, 2), Constant(1, 0, 5)],
            [Constant(0, 1, -3), Constant(0, 0, 4)],
            [Constant(0, 0, 7), Constant(0, 2, -6)],
        ];
        var basis = new DenseMatrix(2, 3, [2, 0, -1, -3, 0, 0]);
        var pieces = SetbackSectorConstraints.Prepare([2, 0], fixedTerms, heights, 0, [.25, 99, -.5], basis);
        await Assert.That(pieces.Scale).IsEqualTo(expected[0]);
        await Assert.That(pieces.Angles.Length).IsEqualTo((int)expected[1]);
        await Assert.That(pieces.Angles.AsSpan().SequenceEqual(expected.AsSpan(2, pieces.Angles.Length))).IsTrue();
        var cursor = 2 + pieces.Angles.Length;
        foreach (var component in pieces.Fixed.Concat(pieces.Free))
        {
            await Assert.That(component.Length).IsEqualTo((int)expected[cursor++]);
            var (u, v) = ((int)expected[cursor++], (int)expected[cursor++]);
            foreach (var piece in component)
            {
                await Assert.That(piece.DegreeU).IsEqualTo(u);
                await Assert.That(piece.DegreeV).IsEqualTo(v);
                await Assert.That(piece.Controls.SequenceEqual(expected.AsSpan(cursor, piece.Controls.Length))).IsTrue();
                cursor += piece.Controls.Length;
            }
        }
        await Assert.That(cursor).IsEqualTo(expected.Length);
    }

    [Test]
    public async Task Should_preserve_patch_piece_coefficient_and_pair_order_when_rows_are_skipped()
    {
        var expected = (await ReadNative())["stable-slots"];
        var patch = SlotPatch([0, Math.PI / 2, Math.PI]);
        var rows = SetbackSectorRows.Create(1, [patch, patch]);
        await Assert.That(rows.SlotCount).IsEqualTo((int)expected[0]);
        var cursor = 1;
        var coefficients = new double[1];
        for (var slot = 0; slot < rows.SlotCount; slot++)
        {
            var present = rows.TryRead(slot, coefficients, out var bound);
            await Assert.That(present).IsEqualTo(expected[cursor++] == 1);
            if (present)
            {
                await Assert.That(coefficients[0]).IsEqualTo(expected[cursor++]);
                await Assert.That(bound).IsEqualTo(expected[cursor++]);
            }
        }
        await Assert.That(cursor).IsEqualTo(expected.Length);
        await Assert.That(rows.Materializations).IsEqualTo((long)rows.SlotCount);
    }

    [Test]
    public async Task Should_preserve_the_strict_curved_margin_at_the_coefficient_threshold()
    {
        var expected = (await ReadNative())["threshold"];
        const double scale = 1.7;
        const double inside = 1e-12 * 13.25 * scale;
        const double threshold = 1e-11 * scale;
        var cursor = 0;
        foreach (var value in new[] { threshold, Math.BitIncrement(threshold), .125 })
        {
            var pieces = new SetbackSectorPieces([0, Math.PI], scale,
                [Scalar(-.37), Scalar(0), Scalar(0)], [Scalar(value), Scalar(0), Scalar(0)]);
            var rows = SetbackSectorRows.Create(1, [new(pieces, -1, inside)]);
            var coefficients = new double[1];
            var present = rows.TryRead(0, coefficients, out var bound);
            await Assert.That(present).IsEqualTo(expected[cursor++] == 1);
            if (present)
            {
                await Assert.That(coefficients[0]).IsEqualTo(expected[cursor++]);
                await Assert.That(bound).IsEqualTo(expected[cursor++]);
            }
        }
    }

    [Test]
    [Arguments("satisfied", 5d, true)]
    [Arguments("near-raw", 4d, false)]
    [Arguments("near-rounded", 4d, true)]
    public async Task Should_skip_clearly_satisfied_rows_and_materialize_near_boundary_rows(string name, double value, bool round)
    {
        var expected = (await ReadNative())[name];
        var fan = Enumerable.Range(0, 17).Select(i => Math.PI * i / 16).ToArray();
        var rows = SetbackSectorRows.Create(1, [SlotPatch(fan)]);
        await CheckScan(rows, [value], round, expected);
    }

    [Test]
    public async Task Should_read_exact_normalized_rows_when_normalization_can_underflow()
    {
        var expected = (await ReadNative())["underflow"];
        var pieces = new SetbackSectorPieces([0, 0], 1, [Scalar(-.5), Scalar(0), Scalar(0)],
            [Scalar(1e-100), Scalar(1e300), Scalar(0), Scalar(0), Scalar(0), Scalar(0)]);
        var rows = SetbackSectorRows.Create(2, [new(pieces, 1, 0)]);
        await CheckScan(rows, [1e100, 0], round: false, expected);
    }

    [Test]
    [Arguments(1d)]
    [Arguments(1e-300)]
    [Arguments(1e280)]
    [Arguments(double.PositiveInfinity)]
    [Arguments(double.NaN)]
    public async Task Should_match_exact_fallback_for_extreme_scales(double scale)
    {
        foreach (var sign in new[] { -1, 1 })
        {
            var unscaled = SlotPatch([0, 0, .123, Math.PI / 2, Math.PI]).Pieces;
            BernsteinTensor[][] Scale(BernsteinTensor[][] components) =>
                Array.ConvertAll(components, component => Array.ConvertAll(component, piece => piece.Scale(scale)));
            var pieces = new SetbackSectorPieces(unscaled.Angles, scale, Scale(unscaled.Fixed), Scale(unscaled.Free));
            var rows = SetbackSectorRows.Create(1, [new(pieces, sign, 1e-12 * 13.25 * scale)]);
            var selected = Enumerable.Range(0, rows.SlotCount).Select(i => i % 7 == 0).ToArray();
            foreach (var y in new[] { -1e300, -5, 0, 1, 4, 5, 1e300, double.PositiveInfinity, double.NaN })
            foreach (var round in new[] { false, true })
            {
                var exact = Scan(rows, [y], round, 1e-12, selected, exact: true);
                var optimized = Scan(rows, [y], round, 1e-12, selected);
                await Assert.That(optimized.SequenceEqual(exact)).IsTrue();
            }
        }
    }

    [Test]
    public async Task Should_match_exact_scan_for_many_signed_directions_near_the_margin()
    {
        const int free = 154;
        var y = Enumerable.Range(0, free).Select(i => i % 3 == 0 ? -.75 : 1.125).ToArray();
        long built = 0;
        long skipped = 0;
        foreach (var sign in new[] { -1, 1 })
        foreach (var delta in new[] { -1, -1e-8, -1e-12, 0, 1e-12, 1e-8, 1 })
        {
            var fixedTerms = new BernsteinTensor[3][];
            var freeTerms = new BernsteinTensor[free * 3][];
            for (var k = 0; k < 3; k++)
            {
                var sum = 0d;
                for (var f = 0; f < free; f++)
                {
                    var coefficient = ((f + k) % 2 == 0 ? 1 : -1) * ((f % 7 + 1) / 13d) * (k + 1);
                    sum += y[f] * coefficient;
                    freeTerms[k * free + f] = Scalar(coefficient);
                }
                fixedTerms[k] = Scalar(-sum + delta);
            }
            var pieces = new SetbackSectorPieces([0, 0, .123, Math.PI / 2, Math.PI], 1, fixedTerms, freeTerms);
            var rows = SetbackSectorRows.Create(free, [new(pieces, sign, 1e-12 * 13.25)]);
            var selected = new bool[rows.SlotCount];
            foreach (var round in new[] { false, true })
            {
                var before = rows.Materializations;
                var optimized = Scan(rows, y, round, 0, selected);
                var work = rows.Materializations - before;
                built += work;
                skipped += rows.SlotCount - work;
                var exact = Scan(rows, y, round, 0, selected, exact: true);
                await Assert.That(optimized.SequenceEqual(exact)).IsTrue();
            }
        }
        await Assert.That(built).IsGreaterThan(0L);
        await Assert.That(skipped).IsGreaterThan(0L);
    }

    [Test]
    public async Task Should_build_the_same_stored_and_streamed_planar_direction_fan()
    {
        var expected = (await ReadNative())["dense-fan"];
        var patch = Bump();
        var rows = SetbackSectorConstraints.CreatePlanarRows([patch, patch], Vertical, [0, .123], [.25],
            new(2, 1, [.3, -2.125]), out var fold)!;
        var (coefficients, bounds) = rows.ReadStored();
        await Assert.That(fold).IsNull();
        await Assert.That(rows.SlotCount).IsEqualTo((int)expected[0]);
        await Assert.That(bounds.Length).IsEqualTo((int)expected[1]);
        var scratch = new double[2];
        var accepted = 0;
        for (var slot = 0; slot < rows.SlotCount; slot++)
        {
            if (!rows.TryRead(slot, scratch, out var b))
                continue;
            if (b != bounds[accepted] || !scratch.AsSpan().SequenceEqual(coefficients.GetRowSpan(accepted)))
                throw new InvalidOperationException($"Stored and streamed coefficients differ at slot {slot}.");
            accepted++;
        }
        await Assert.That(accepted).IsEqualTo(bounds.Length);
        var cursor = 2;
        for (var row = 0; row < accepted; row += 251)
        {
            await Assert.That(coefficients[row, 0]).IsEqualTo(expected[cursor++]).Within(2e-14);
            await Assert.That(coefficients[row, 1]).IsEqualTo(expected[cursor++]).Within(2e-14);
            await Assert.That(bounds[row]).IsEqualTo(expected[cursor++]).Within(2e-14);
        }
        await Assert.That(cursor).IsEqualTo(expected.Length);
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_solve_native_bump_constraints_and_certify_the_resulting_patch(bool round)
    {
        var expected = (await ReadNative())[round ? "solve-rounded" : "solve-raw"];
        var patch = Bump();
        var rows = SetbackSectorConstraints.CreatePlanarRows([patch], Vertical, [-1], [0], new(1, 1, [1]), out var fold)!;
        await Assert.That(fold).IsNull();
        var (c, bounds) = rows.ReadStored();
        var satisfyPositive = true;
        var satisfyNegative = true;
        for (var i = 0; i < bounds.Length; i++)
        {
            satisfyPositive &= c[i, 0] >= bounds[i];
            satisfyNegative &= -c[i, 0] >= bounds[i];
        }
        await Assert.That(satisfyPositive && !satisfyNegative).IsTrue();
        var result = SetbackQuadraticProgram.Solve(new(1, 1, [1]), [2], rows, 1e-13, round, out var work);
        await Assert.That(result.Status).IsEqualTo(SetbackQuadraticStatus.Solved);
        await Assert.That(result.Solution![0]).IsEqualTo(expected[0]).Within(4e-15);
        await Assert.That(work.Materializations).IsEqualTo((long)expected[2]);
        await Assert.That(work.PeakRowsHeld).IsEqualTo((int)expected[3]);
        await Assert.That(work.Steps).IsEqualTo((long)expected[4]);
        var net = patch.Evaluate(result.Solution!, Vertical);
        var failure = SetbackPatchConvexity.FindFirstUncertified([net], [], Vertical);
        await Assert.That(failure is null).IsEqualTo(expected[1] == 1);
    }

    [Test]
    public async Task Should_identify_the_folded_projection_before_building_constraint_rows()
    {
        var expected = (await ReadNative())["fold"];
        var rows = SetbackSectorConstraints.CreatePlanarRows([Bump(), Bump(folded: true)], Vertical, [-1, -1], [0],
            new(1, 1, [1]), out var fold);
        await Assert.That(rows).IsNull();
        await Assert.That(fold).IsEqualTo((int?)expected[0]);
    }

    [Test]
    public async Task Should_accept_empty_pieces_and_reject_mismatched_or_overflowing_dimensions()
    {
        var empty = new SetbackSectorPieces([0, Math.PI], 0, [[], [], []], []);
        var rows = SetbackSectorRows.Create(0, [new(empty, 1, 0)]);
        await Assert.That(rows.SlotCount).IsEqualTo(0);
        await Assert.That(Scan(rows, [], false, 0, []).Count).IsEqualTo(0);
        await Assert.That(() => rows.TryRead(0, [], out _)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => SetbackSectorRows.Create(int.MaxValue, [])).Throws<OverflowException>();
        await Assert.That(() => SetbackSectorRows.Create(0, [new(empty with { Angles = [] }, 1, 0)])).Throws<ArgumentException>();
        var incompatible = SlotPatch([0, Math.PI]);
        incompatible.Pieces.Free[1] = [BernsteinTensor.Constant(0)];
        await Assert.That(() => SetbackSectorRows.Create(1, [incompatible])).Throws<ArgumentException>();
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("setback_sectors", "TEDTOOLKIT_SETBACK_SECTORS_REFERENCE");

    private static async Task CheckScan(SetbackSectorRows rows, double[] variables, bool round, double[] expected)
    {
        var selected = new bool[rows.SlotCount];
        var actual = Scan(rows, variables, round, 0, selected);
        await Assert.That(rows.SlotCount).IsEqualTo((int)expected[0]);
        await Assert.That(rows.Materializations).IsEqualTo((long)expected[1]);
        await Assert.That(actual.Count).IsEqualTo((expected.Length - 2) / 2);
        for (var i = 0; i < actual.Count; i++)
        {
            var (slack, slot) = actual[i];
            await Assert.That(slot).IsEqualTo((int)expected[2 + 2 * i]);
            var nativeSlack = expected[3 + 2 * i];
            var tolerance = Math.Abs(nativeSlack) < 1e-200 ? Math.Abs(nativeSlack) * 1e-12 : 2e-14;
            await Assert.That(slack).IsEqualTo(nativeSlack).Within(tolerance);
        }
        await Assert.That(actual.SequenceEqual(Scan(rows, variables, round, 0, selected, exact: true))).IsTrue();
    }

    private static List<(double Slack, int Slot)> Scan(SetbackSectorRows rows, double[] variables, bool round, double tolerance,
        bool[] selected, bool exact = false)
    {
        SetbackConstraintSource source = exact ? new ExactRows(rows) : rows;
        var violations = new List<(double Slack, int Slot)>();
        source.FindViolations(variables, tolerance, selected, round, new double[variables.Length], violations);
        return violations;
    }

    private static BernsteinTensor Constant(int u, int v, double value) =>
        new(u, v, Enumerable.Repeat(value, (u + 1) * (v + 1)).ToArray());

    private static BernsteinTensor[] Scalar(double value) => [BernsteinTensor.Constant(value)];

    private static SetbackSectorPatch SlotPatch(double[] fan)
    {
        BernsteinTensor[][] constants = [[new(0, 1, [-1, -2]), new(0, 1, [-3, -4])],
            [Constant(0, 1, 0), Constant(0, 1, 0)], [new(0, 1, [-1, -2]), new(0, 1, [-3, -4])]];
        BernsteinTensor[][] free = [[Constant(0, 1, 1), Constant(0, 1, 1)],
            [Constant(0, 1, 0), Constant(0, 1, 0)], [Constant(0, 1, 1), Constant(0, 1, 1)]];
        return new(new(fan, 1, constants, free), 1, 1e-12);
    }

    private static SetbackAffinePatch Bump(bool folded = false)
    {
        var controls = new HomogeneousPoint3d[9];
        var bump = new double[9];
        for (var i = 0; i <= 2; i++)
        for (var j = 0; j <= 2; j++)
        {
            var x = folded ? (i == 1 ? -1 : 1) : i / 2d;
            controls[i * 3 + j] = HomogeneousPoint3d.FromCartesian(new(x, j / 2d, 0));
            bump[i * 3 + j] = (i == 2 ? 1 : 0) + (j == 2 ? 1 : 0);
        }
        return new(new(2, 2, controls), [new(0, new(2, 2, bump))]);
    }

    private sealed class ExactRows(SetbackSectorRows rows) : SetbackConstraintSource(rows.SlotCount)
    {
        internal override bool TryRead(int slot, Span<double> coefficients, out double lowerBound) =>
            rows.TryRead(slot, coefficients, out lowerBound);
    }
}
