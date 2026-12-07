using System.Text.Json;

namespace TedToolkit.Geometry.Sketch.Tests.SketchConstraintSolverTests;

internal sealed class ConicTests
{
    private static readonly SketchCurveRef2d Curve = new(SketchCurveKind2d.Conic, 0);
    private static readonly SketchConstraintRef2d Attachment = new(SketchConstraintFamily2d.PointCurve, 0);

    /// <summary>Checks conic incidence, control-point motion, dimensions and rollback against pinned SolidCraft.</summary>
    [Test]
    public async Task Should_match_pinned_conic_constraints()
    {
        var path = Path.Combine(AppContext.BaseDirectory, "Reference", "conic_constraints.solidcraft.json");
        using var input = File.OpenRead(path);
        var reference = JsonSerializer.Deserialize<NativeReference>(input, JsonSerializerOptions.Web)
            ?? throw new InvalidDataException("The native conic reference is empty.");
        await Assert.That(reference.Commit).IsEqualTo("13a6beea21ffc0b256c746c4d794a2e9fa572c89");
        await Assert.That(reference.Cases.Length).IsEqualTo(8);

        foreach (var test in reference.Cases)
        {
            var (result, edited) = Solve(test);
            await Assert.That(result.DegreesOfFreedom).IsEqualTo(test.DegreesOfFreedom).Because(test.Name);
            await Assert.That(result.Conics.Single()).IsEqualTo(new SketchConic2d(0, 1, 2, test.Rho)).Because(test.Name);
            for (var index = 0; index < test.Positions.Length; index++)
                await AssertPoint(result.Points[index].Position, test.Positions[index], test.Name);

            await AssertPoint(result.GetPointAlong(Curve, 0.27), test.Measured, test.Name);
            if (!result.Succeeded)
                await Assert.That(result.FailingConstraints.Single()).IsEqualTo(Attachment).Because(test.Name);
            else
                await Assert.That(result.ConicDetermined.Single()).IsTrue().Because(test.Name);

            if (test.Edited is not { } expectedEdit)
                continue;

            if (edited is null)
                throw new InvalidOperationException($"The dimension transaction was skipped for {test.Name}.");

            await Assert.That(edited.Succeeded).IsEqualTo(expectedEdit.Succeeded).Because(test.Name);
            await Assert.That(edited.Conics.SequenceEqual(result.Conics)).IsTrue().Because(test.Name);
            for (var index = 0; index < expectedEdit.Positions.Length; index++)
                await AssertPoint(edited.Points[index].Position, expectedEdit.Positions[index], test.Name);
        }
    }

    /// <summary>Rejects missing control sites, out-of-range shape values, and self-referential fractions.</summary>
    [Test]
    public async Task Should_reject_invalid_conic_operands()
    {
        SketchPoint2d[] points = [new(new(0, 0)), new(new(2, 4)), new(new(4, 0))];
        await Assert.That(() => SketchConstraintSolver.Solve(new SketchSolveRequest2d(points)
        {
            Conics = new SketchConic2d[] { new(0, 3, 2, 0.5) },
        })).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => SketchConstraintSolver.Solve(new SketchSolveRequest2d(points)
        {
            Conics = new SketchConic2d[] { new(0, 1, 2, 1e-6) },
        })).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => SketchConstraintSolver.Solve(new SketchSolveRequest2d(points)
        {
            Conics = new SketchConic2d[] { new(0, 1, 2, 0.5) },
            PointCurveConstraints = new PointCurveConstraint2d[] { new(PointCurveConstraintKind.PointAlong, 1, Curve) { Value = 0.5 } },
        })).Throws<ArgumentOutOfRangeException>();
    }

    /// <summary>Preserves a conic attachment when an unrelated pattern changes the dense point layout.</summary>
    [Test]
    public async Task Should_preserve_a_base_conic_through_pattern_rebinding()
    {
        SketchPoint2d[] points = [new(new(-4, 0), true), new(new(0, 8), true), new(new(4, 0), true),
            new(new(0, 6)), new(new(10, 8), true)];
        var conic = new SketchConic2d(0, 1, 2, 0.5);
        var geometry = new SketchSolveRequest2d(points) { Conics = new[] { conic } };
        var first = new SketchPatternPlacement2d(1, 0) { Offset = new(5, 0) };
        var pattern = SketchPattern2d.Create([4], [], [first]);
        var previous = pattern.Instantiate(geometry);
        var current = pattern.WithPlacements([]).Instantiate(geometry);
        var rebound = current.RemapConstraintsFrom(previous, new SketchSolveRequest2d(points)
        {
            PointCurveConstraints = [new(PointCurveConstraintKind.OnCurve, 3, Curve)],
        });
        var solved = SketchConstraintSolver.Solve(current.CreateRequest(rebound));

        await Assert.That(solved.Succeeded).IsTrue();
        await Assert.That(solved.Conics.Single()).IsEqualTo(conic);
        await AssertPoint(solved.Points[3].Position, [0, 4], "base conic");
    }

    private static (SketchSolveResult2d Result, SketchSolveResult2d? Edited) Solve(NativeCase test)
    {
        var points = Array.ConvertAll(test.Points, point => new SketchPoint2d(new(point.X, point.Y), point.IsFixed));
        var relation = test.Fraction is { } fraction
            ? new PointCurveConstraint2d(PointCurveConstraintKind.PointAlong, 3, Curve) { Value = fraction }
            : new PointCurveConstraint2d(PointCurveConstraintKind.OnCurve, 3, Curve);
        PointConstraint2d[] constraints = test.VerticalTo is { } anchor ? [new(PointConstraintKind.Vertical, 3, anchor)] : [];
        var request = new SketchSolveRequest2d(points)
        {
            Conics = new SketchConic2d[] { new(0, 1, 2, test.Rho) },
            PointConstraints = constraints,
            PointCurveConstraints = new[] { relation },
        };
        var result = SketchConstraintSolver.Solve(request);
        var edited = test.Edited is { } edit
            ? SketchConstraintSolver.SolveAfterDimensionEdit(request, result, [new(Attachment, edit.Fraction)])
            : null;
        return (result, edited);
    }

    private static async Task AssertPoint(Point2d actual, double[] expected, string name)
    {
        await Assert.That(actual.X).IsEqualTo(expected[0]).Within(1e-7).Because(name);
        await Assert.That(actual.Y).IsEqualTo(expected[1]).Within(1e-7).Because(name);
    }

    private sealed record NativePoint(double X, double Y, bool IsFixed);
    private sealed record NativeEdit(double Fraction, bool Succeeded, double[][] Positions);
    private sealed record NativeCase(string Name, NativePoint[] Points, double Rho, double? Fraction, int? VerticalTo,
        int? DegreesOfFreedom, double[][] Positions, double[] Measured, NativeEdit? Edited);
    private sealed record NativeReference(string Commit, NativeCase[] Cases);
}
