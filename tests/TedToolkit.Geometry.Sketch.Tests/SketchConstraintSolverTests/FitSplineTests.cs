using System.Text.Json;

namespace TedToolkit.Geometry.Sketch.Tests.SketchConstraintSolverTests;

internal sealed class FitSplineTests
{
    private static readonly SketchCurveRef2d Curve = new(SketchCurveKind2d.FitSpline, 0);
    private static readonly SketchConstraintRef2d Attachment = new(SketchConstraintFamily2d.PointCurve, 0);
    private static readonly double[] Fractions = [0, 0.21, 0.68, 1];

    /// <summary>Compares fit sites, tangent handles, length fractions, edits, and closed-spline rollback with SolidCraft.</summary>
    [Test]
    public async Task Should_match_the_pinned_fit_spline_constraints()
    {
        var path = Path.Combine(AppContext.BaseDirectory, "Reference", "fit_spline_constraints.solidcraft.json");
        using var input = File.OpenRead(path);
        var reference = JsonSerializer.Deserialize<NativeReference>(input, JsonSerializerOptions.Web)
            ?? throw new InvalidDataException("The native fit spline reference is empty.");
        await Assert.That(reference.Commit).IsEqualTo("13a6beea21ffc0b256c746c4d794a2e9fa572c89");
        await Assert.That(reference.Cases.Length).IsEqualTo(10);

        foreach (var test in reference.Cases)
        {
            var (result, edited) = Solve(test);
            await Assert.That(result.DegreesOfFreedom).IsEqualTo(test.DegreesOfFreedom).Because(test.Name);
            await AssertPose(result, test.Positions, test.Name);
            var binding = result.FitSplines.Single();
            await Assert.That(binding.Points.SequenceEqual(test.Sites)).IsTrue().Because(test.Name);
            await Assert.That(binding.TangentHandles.SequenceEqual(test.Handles)).IsTrue().Because(test.Name);
            for (var index = 0; index < Fractions.Length; index++)
                await AssertPoint(result.GetPointAlong(Curve, Fractions[index]), test.Measurements[index], test.Name);

            if (result.Succeeded)
                await Assert.That(result.FitSplineDetermined.Single()).IsTrue().Because(test.Name);
            else if (test.Incidence.HasValue)
                await Assert.That(result.FailingConstraints.Single()).IsEqualTo(Attachment).Because(test.Name);

            if (result.Succeeded && test.Periodic)
            {
                await Assert.That(result.Points[test.Sites[0]].Position).IsEqualTo(result.Points[test.Sites[^1]].Position);
                var shape = result.GetFitSpline(0);
                var first = shape.EvaluateJet(shape.DomainStart);
                var last = shape.EvaluateJet(shape.DomainEnd, SplineKnotSide.Left);
                await AssertVector(first.FirstDerivative, last.FirstDerivative, test.Name);
                if (test.Handles.Length == 0)
                    await AssertVector(first.SecondDerivative, last.SecondDerivative, test.Name);
            }

            if (test.Edited is not { } expected)
                continue;
            if (edited is null)
                throw new InvalidOperationException($"The fraction transaction was skipped for {test.Name}.");
            await Assert.That(edited.Succeeded).IsEqualTo(expected.Succeeded).Because(test.Name);
            await AssertPose(edited, expected.Positions, test.Name);
        }
    }

    /// <summary>Rejects reused handle addresses and a fraction attached to its spline's own handle.</summary>
    [Test]
    public async Task Should_validate_fit_spline_handle_bindings()
    {
        SketchPoint2d[] points = [new(new(0, 0)), new(new(5, 0)), new(new(1, 2)), new(new(4, 1))];
        await Assert.That(() => SketchConstraintSolver.Solve(new SketchSolveRequest2d(points)
        {
            FitSplines = [new([0, 1]) { TangentHandles = [2, 2] }],
        })).Throws<ArgumentException>();
        await Assert.That(() => SketchConstraintSolver.Solve(new SketchSolveRequest2d(points)
        {
            FitSplines = [new([0, 1]) { TangentHandles = [2, 3] }],
            PointCurveConstraints = [new(PointCurveConstraintKind.PointAlong, 2, Curve) { Value = 0.5 }],
        })).Throws<ArgumentOutOfRangeException>();
    }

    private static (SketchSolveResult2d Result, SketchSolveResult2d? Edited) Solve(NativeCase test)
    {
        var points = Array.ConvertAll(test.Points, point => new SketchPoint2d(new(point.X, point.Y), point.IsFixed));
        var spline = new SketchFitSpline2d([.. test.Sites], test.Periodic, test.Fixed) { TangentHandles = [.. test.Handles] };
        var relations = new List<PointConstraint2d>();
        if (test.Vertical is { } column)
            relations.Add(new(PointConstraintKind.Vertical, column[0], column[1]));
        if (test.Coincidence is { } pair)
            relations.Add(new(PointConstraintKind.Coincident, pair[0], pair[1]));
        var attachments = new List<PointCurveConstraint2d>();
        if (test.Incidence is { } point)
            attachments.Add(new(PointCurveConstraintKind.OnCurve, point, Curve));
        attachments.AddRange(test.Along.Select(item => new PointCurveConstraint2d(PointCurveConstraintKind.PointAlong, item.Point, Curve)
            { Value = item.Fraction }));
        var request = new SketchSolveRequest2d(points)
        {
            FitSplines = new[] { spline },
            PointConstraints = relations.ToArray(),
            PointCurveConstraints = attachments.ToArray(),
        };
        var result = SketchConstraintSolver.Solve(request);
        var edited = test.Edited is { } edit
            ? SketchConstraintSolver.SolveAfterDimensionEdit(request, result, [new(Attachment, edit.Fraction)])
            : null;
        return (result, edited);
    }

    private static async Task AssertPose(SketchSolveResult2d actual, double[][] expected, string name)
    {
        await Assert.That(actual.Points.Length).IsEqualTo(expected.Length).Because(name);
        for (var index = 0; index < expected.Length; index++)
            await AssertPoint(actual.Points[index].Position, expected[index], name);
    }

    private static async Task AssertPoint(Point2d actual, double[] expected, string name)
    {
        await Assert.That(actual.X).IsEqualTo(expected[0]).Within(1e-7).Because(name);
        await Assert.That(actual.Y).IsEqualTo(expected[1]).Within(1e-7).Because(name);
    }

    private static async Task AssertVector(Vector3d first, Vector3d second, string name)
    {
        await Assert.That(first.X).IsEqualTo(second.X).Within(1e-9).Because(name);
        await Assert.That(first.Y).IsEqualTo(second.Y).Within(1e-9).Because(name);
    }

    private sealed record NativePoint(double X, double Y, bool IsFixed);
    private sealed record NativeAlong(int Point, double Fraction);
    private sealed record NativeEdit(double Fraction, bool Succeeded, double[][] Positions);
    private sealed record NativeCase(string Name, NativePoint[] Points, int[] Sites, int[] Handles, bool Fixed, bool Periodic,
        int? Incidence, NativeAlong[] Along, int[]? Vertical, int[]? Coincidence, int? DegreesOfFreedom, double[][] Positions,
        double[][] Measurements, NativeEdit? Edited);
    private sealed record NativeReference(string Commit, NativeCase[] Cases);
}
