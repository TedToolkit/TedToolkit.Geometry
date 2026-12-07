using System.Text.Json;

namespace TedToolkit.Geometry.Sketch.Tests.SketchConstraintSolverTests;

internal sealed class EllipseTests
{
    private static readonly SketchCurveRef2d FirstEllipse = new(SketchCurveKind2d.Ellipse, 0);
    private static readonly double[] Fractions = [0.18, 0.32, 0.61, 0.82];

    /// <summary>Checks independent and coupled ellipse degrees of freedom and geometry against the native solver.</summary>
    [Test]
    public async Task Should_match_pinned_ellipse_constraints()
    {
        var path = Path.Combine(AppContext.BaseDirectory, "Reference", "ellipse_constraints.solidcraft.json");
        using var input = File.OpenRead(path);
        var reference = JsonSerializer.Deserialize<NativeReference>(input, JsonSerializerOptions.Web)
            ?? throw new InvalidDataException("The native ellipse reference is empty.");
        await Assert.That(reference.Commit).IsEqualTo("13a6beea21ffc0b256c746c4d794a2e9fa572c89");
        await Assert.That(reference.Cases.Length).IsEqualTo(8);

        foreach (var test in reference.Cases)
        {
            var (solved, edited, radiusResidual) = Solve(test);
            await Assert.That(solved.DegreesOfFreedom).IsEqualTo(test.DegreesOfFreedom).Because(test.Name);
            await AssertPose(solved, test.Positions, test.Radii, test.Name);
            for (var index = 0; index < Fractions.Length; index++)
                await AssertPoint(solved.GetPointAlong(FirstEllipse, Fractions[index]), test.Measurements[index], test.Name);

            if (test.Radius.HasValue)
                await Assert.That(radiusResidual ?? double.PositiveInfinity).IsLessThanOrEqualTo(1e-9).Because(test.Name);
            if (test.Bindings.Length == 0 && test.Equal is null && test.Radius is null)
                await Assert.That(solved.EllipseRadiusDetermined[0]).IsFalse().Because(test.Name);
            if (solved.DegreesOfFreedom == 0)
                await Assert.That(solved.EllipseDetermined.All(determined => determined)).IsTrue().Because(test.Name);
            if (!solved.Succeeded)
            {
                await Assert.That(solved.Ellipses.SequenceEqual(test.Ellipses)).IsTrue().Because(test.Name);
                await Assert.That(solved.FailingConstraints.Single())
                    .IsEqualTo(new SketchConstraintRef2d(SketchConstraintFamily2d.PointCurve, 0)).Because(test.Name);
            }

            if (test.Edited is not { } expected)
                continue;

            if (edited is null)
                throw new InvalidOperationException($"The radius edit was skipped for {test.Name}.");
            await Assert.That(edited.Succeeded).IsEqualTo(expected.Succeeded).Because(test.Name);
            await AssertPose(edited, expected.Positions, expected.Radii, test.Name);
        }
    }

    private static (SketchSolveResult2d Solved, SketchSolveResult2d? Edited, double? RadiusResidual) Solve(NativeCase test)
    {
        var points = Array.ConvertAll(test.Points, point => new SketchPoint2d(new(point.X, point.Y), point.IsFixed));
        PointConstraint2d[] pointConstraints = test.Horizontal is { } line
            ? [new(PointConstraintKind.Horizontal, line[0], line[1])] : [];
        CurvePairConstraint2d[] pairs = test.Equal is { } equal
            ? [new(CurvePairConstraintKind.EqualEllipseAxes, new(SketchCurveKind2d.Ellipse, equal[0]),
                new(SketchCurveKind2d.Ellipse, equal[1]))] : [];
        EllipseRadiusConstraint2d[] radii = test.Radius is { } radius ? [radius] : [];
        var request = new SketchSolveRequest2d(points)
        {
            Ellipses = test.Ellipses,
            EllipseRadii = radii,
            PointConstraints = pointConstraints,
            CurvePairConstraints = pairs,
            PointCurveConstraints = Array.ConvertAll(test.Bindings, binding =>
                new PointCurveConstraint2d(binding.Fraction.HasValue ? PointCurveConstraintKind.PointAlong :
                    PointCurveConstraintKind.OnCurve, binding.Point, new(SketchCurveKind2d.Ellipse, binding.Ellipse))
                    { Value = binding.Fraction.GetValueOrDefault() }),
        };
        var result = SketchConstraintSolver.Solve(request);
        var address = new SketchConstraintRef2d(SketchConstraintFamily2d.EllipseRadius, 0);
        var edited = test.Edited is { } edit
            ? SketchConstraintSolver.SolveAfterDimensionEdit(request, result, [new(address, edit.Value)])
            : null;
        var radiusResidual = radii.Length == 0 ? null : SketchConstraintSolver.GetConstraintResidual(
            new SketchSolveRequest2d(result.Points.AsSpan()) { Ellipses = result.Ellipses.AsSpan(), EllipseRadii = radii }, address);
        return (result, edited, radiusResidual);
    }

    private static async Task AssertPose(SketchSolveResult2d actual, double[][] positions, double[] radii, string name)
    {
        await Assert.That(actual.Points.Length).IsEqualTo(positions.Length).Because(name);
        for (var index = 0; index < positions.Length; index++)
            await AssertPoint(actual.Points[index].Position, positions[index], name);

        await Assert.That(actual.Ellipses.Length).IsEqualTo(radii.Length).Because(name);
        for (var index = 0; index < radii.Length; index++)
        {
            var setup = actual.Ellipses[index];
            var expectedMajor = new Point2d(positions[setup.Center][0], positions[setup.Center][1])
                .DistanceTo(new(positions[setup.MajorAxisEnd][0], positions[setup.MajorAxisEnd][1]));
            var (major, minor) = actual.GetEllipseRadii(index);
            await Assert.That(major).IsEqualTo(expectedMajor).Within(1e-7).Because(name);
            await Assert.That(minor).IsEqualTo(radii[index]).Within(1e-7).Because(name);
        }
    }

    private static async Task AssertPoint(Point2d actual, double[] expected, string name)
    {
        await Assert.That(actual.X).IsEqualTo(expected[0]).Within(1e-7).Because(name);
        await Assert.That(actual.Y).IsEqualTo(expected[1]).Within(1e-7).Because(name);
    }

    private sealed record NativePoint(double X, double Y, bool IsFixed);
    private sealed record NativeBinding(int Point, int Ellipse, double? Fraction);
    private sealed record NativeEdit(double Value, bool Succeeded, double[][] Positions, double[] Radii);
    private sealed record NativeCase(string Name, NativePoint[] Points, SketchEllipse2d[] Ellipses, NativeBinding[] Bindings,
        int[]? Horizontal, int[]? Equal, EllipseRadiusConstraint2d? Radius, int? DegreesOfFreedom, double[][] Positions,
        double[] Radii, double[][] Measurements, NativeEdit? Edited);
    private sealed record NativeReference(string Commit, NativeCase[] Cases);
}
