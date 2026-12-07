using System.Text.Json;
using DenseRecoveryWork = TedToolkit.Geometry.Sketch.SketchConstraintSolver.DenseRecoveryWork;
using SparseJacobianRow = TedToolkit.Geometry.Sketch.SketchConstraintSolver.SparseJacobianRow;
using SparseNormalStep = TedToolkit.Geometry.Sketch.SketchConstraintSolver.SparseNormalStep;

namespace TedToolkit.Geometry.Sketch.Tests.SketchConstraintSolverTests;

internal sealed class SparseRecoveryTests
{
    [Test]
    public async Task Should_retry_a_rejected_sparse_pivot_and_keep_the_next_steps_independent()
    {
        const int Width = 66;
        const double Damping = 0.001;
        var recovered = NativeCase.Read("dense-pivot-recovers-weak-direction");
        var singular = NativeCase.Read("a-truly-singular-normal-is-refused");
        var ordinary = NativeCase.Read("the-next-well-scaled-step-stays-sparse");
        var jacobian = new SparseJacobianRow[Width];
        jacobian[0] = new([0, 1], [1e9, 1e9]);
        jacobian[1] = new([1], [16]);
        for (var column = 2; column < jacobian.Length; column++)
            jacobian[column] = new([column], [1]);
        var errors = new double[Width];
        errors[1] = 16;
        var solver = SparseNormalStep.TryCreate(Width, jacobian, CancellationToken.None)!;
        var budget = new DenseRecoveryWork();
        budget.TrySpend(64_000_000 - 5_000);

        var restored = solver.Solve(jacobian, errors, Damping, null, CancellationToken.None, budget);
        var blocked = solver.Solve(jacobian, errors, Damping, null, CancellationToken.None, budget);
        jacobian[1].Values[0] = 0;
        var refused = solver.Solve(jacobian, errors, Damping, null, CancellationToken.None);
        jacobian[1].Values[0] = 16;
        jacobian[0].Values[0] = jacobian[0].Values[1] = 2;
        var next = solver.Solve(jacobian, errors, Damping, null, CancellationToken.None, budget);

        await Assert.That(blocked is not null).IsEqualTo(recovered.Factored);
        await Assert.That(budget.Exhausted).IsTrue();
        await Assert.That(restored is not null).IsEqualTo(recovered.Succeeded);
        await CheckStep(restored!, recovered.Values);
        await Assert.That(refused is not null).IsEqualTo(singular.Succeeded);
        await Assert.That(next is not null).IsEqualTo(ordinary.Factored);
        await CheckStep(next!, ordinary.Values);
    }

    [Test]
    public async Task Should_cancel_the_normal_step_before_factoring_or_recovering()
    {
        SparseJacobianRow[] jacobian = [new([0, 1], [1e9, 1e9]), new([1], [16])];
        var solver = SparseNormalStep.TryCreate(2, jacobian, CancellationToken.None)!;

        await Assert.That(() => solver.Solve(jacobian, [0, 16], 0.001, null, new CancellationToken(true)))
            .Throws<OperationCanceledException>();
    }

    [Test]
    [Arguments(false, "translate-a-short-pattern-rail")]
    [Arguments(true, "conflicting-short-rail")]
    public async Task Should_translate_a_short_pattern_axis_or_keep_the_original_pose_on_conflict(bool conflict, string name)
    {
        var native = NativeCase.Read(name);
        SketchPoint2d[] points =
        [new(new(0, 0), true), new(new(0, -2), true), new(new(0, 2), true), new(new(10_000, 0), true), new(new(0, 0)), new(new(0.0001, 0))];
        var dimensions = new List<PointConstraint2d>();
        for (var index = 0; index < 128; index++)
            dimensions.Add(new(PointConstraintKind.DistanceX, 4, 5) { Value = 0.0001 });
        for (var index = 0; index < 4; index++)
        {
            dimensions.Add(new(PointConstraintKind.DistanceY, 1, 4) { Value = 3 });
            if (conflict)
                dimensions.Add(new(PointConstraintKind.DistanceY, 2, 4) { Value = 3 });
        }
        var result = SketchConstraintSolver.Solve(new SketchSolveRequest2d(points)
        {
            Segments = [new(4, 5)],
            PointConstraints = dimensions.ToArray(),
            PatternPoints = [new(0, 3) { FirstDirection = new(0, new(10_000, 0)) }],
        });

        await Assert.That(result.Succeeded).IsEqualTo(native.Succeeded);
        await Assert.That(result.Points.SequenceEqual(points)).IsEqualTo(native.Unchanged);
        await Assert.That(result.ExceededSolveBudget).IsFalse();
        await Assert.That(result.Points[4].Position.Y).IsEqualTo(native.Values[0]).Within(1e-8);
        await Assert.That(result.Points[5].Position.Y).IsEqualTo(native.Values[1]).Within(1e-8);
        await Assert.That(result.Points[5].Position.X - result.Points[4].Position.X).IsEqualTo(native.Values[2]).Within(1e-9);
        if (conflict)
        {
            await Assert.That(result.FailingConstraints.Length).IsEqualTo(8);
            await Assert.That(result.FailingConstraints.All(address => address.Family == SketchConstraintFamily2d.Point && address.Index >= 128)).IsTrue();
        }
    }

    private static async Task CheckStep(double[] step, double[] reference)
    {
        await Assert.That(step[0]).IsEqualTo(reference[0]).Within(1e-12);
        await Assert.That(step[1]).IsEqualTo(reference[1]).Within(1e-12);
        await Assert.That(step.Skip(2).All(value => value == 0)).IsTrue();
    }

    private sealed record NativeCase(string Name, bool Succeeded, bool Factored, bool Unchanged, double[] Values)
    {
        internal static NativeCase Read(string name)
        {
            var path = Path.Combine(AppContext.BaseDirectory, "Reference", "sparse_recovery.solidcraft.json");
            using var input = File.OpenRead(path);
            var run = JsonSerializer.Deserialize<NativeRun>(input, JsonSerializerOptions.Web);
            if (run?.Commit != "13a6beea21ffc0b256c746c4d794a2e9fa572c89")
                throw new InvalidDataException("The sparse recovery reference must match the SolidCraft pin.");
            return run.Cases.Single(observation => observation.Name == name);
        }
    }

    private sealed record NativeRun(string Commit, NativeCase[] Cases);
}
