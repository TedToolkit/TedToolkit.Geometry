using System.Collections.Immutable;
using System.Text.Json;

namespace TedToolkit.Geometry.Sketch.Tests.SketchConstraintSolverTests;

internal sealed class ControlSplineTests
{
    private static readonly SketchCurveRef2d Curve = new(SketchCurveKind2d.ControlSpline, 0);
    private static readonly SketchConstraintRef2d Attachment = new(SketchConstraintFamily2d.PointCurve, 0);
    private static readonly double[] SampleFractions = [0, 0.21, 0.68, 1];

    /// <summary>Compares fixed and moving control-spline geometry, rank, fractions, and rollback with SolidCraft.</summary>
    [Test]
    public async Task Should_match_the_pinned_control_spline_constraints()
    {
        var path = Path.Combine(AppContext.BaseDirectory, "Reference", "control_spline_constraints.solidcraft.json");
        using var input = File.OpenRead(path);
        var reference = JsonSerializer.Deserialize<NativeReference>(input, JsonSerializerOptions.Web)
            ?? throw new InvalidDataException("The native control-spline reference is empty.");
        await Assert.That(reference.Commit).IsEqualTo("13a6beea21ffc0b256c746c4d794a2e9fa572c89");
        await Assert.That(reference.Cases.Length).IsEqualTo(8);

        foreach (var test in reference.Cases)
        {
            var (result, edited, extra) = Solve(test);
            await Assert.That(result.DegreesOfFreedom).IsEqualTo(test.DegreesOfFreedom).Because(test.Name);
            await AssertPose(result, test.Positions, test.Name);
            var spline = result.GetControlSpline(0);
            await Assert.That(result.ControlSplines.Single().Points.Length).IsEqualTo(test.Controls).Because(test.Name);
            for (var index = 0; index < SampleFractions.Length; index++)
                await AssertPoint(result.GetPointAlong(Curve, SampleFractions[index]), test.Measurements[index], test.Name);

            if (!result.Succeeded)
                await Assert.That(result.FailingConstraints.Single()).IsEqualTo(Attachment).Because(test.Name);
            else
                await Assert.That(result.ControlSplineDetermined.Single()).IsTrue().Because(test.Name);

            if (test.Periodic)
                await Assert.That(result.GetPointAlong(Curve, 0).DistanceTo(result.GetPointAlong(Curve, 1)))
                    .IsLessThan(1e-10).Because(test.Name);

            if (test.ExactIncidence is { } fraction)
            {
                var at = spline.Evaluate(spline.DomainStart + (spline.DomainEnd - spline.DomainStart) * fraction);
                await AssertPoint(new(at.X, at.Y), test.Positions[^1], test.Name);
                if (extra is null)
                    throw new InvalidOperationException("The weighted cubic fraction solve was skipped.");
                await Assert.That(extra.Succeeded).IsTrue().Because(test.Name);
                await AssertPoint(extra.Points[^1].Position, test.Measurements[2], test.Name);
            }

            if (test.Edit is not { } edit)
                continue;
            if (edited is null)
                throw new InvalidOperationException($"The fraction transaction was skipped for {test.Name}.");
            await Assert.That(edited.Succeeded).IsEqualTo(edit.Succeeded).Because(test.Name);
            await AssertPose(edited, edit.Positions, test.Name);
        }
    }

    /// <summary>Rejects control weights without a knot vector and a period whose degree cannot close the polygon.</summary>
    [Test]
    public async Task Should_reject_invalid_control_spline_definitions()
    {
        SketchPoint2d[] points = [new(new(-4, 0)), new(new(0, 8)), new(new(4, 0))];
        await Assert.That(() => SketchConstraintSolver.Solve(new SketchSolveRequest2d(points)
        {
            ControlSplines = [new([0, 1, 2], 2) { Weights = [1, 2, 1] }],
        })).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => SketchConstraintSolver.Solve(new SketchSolveRequest2d(points)
        {
            ControlSplines = [new([0, 1, 2], 3, IsPeriodic: true)],
        })).Throws<ArgumentOutOfRangeException>();
    }

    private static (SketchSolveResult2d Result, SketchSolveResult2d? Edited, SketchSolveResult2d? Extra) Solve(NativeCase test)
    {
        var points = Array.ConvertAll(test.Points, point => new SketchPoint2d(new(point.X, point.Y), point.IsFixed));
        var spline = new SketchControlSpline2d(Enumerable.Range(0, test.Controls).ToImmutableArray(), test.Degree,
            test.Periodic, test.Fixed) { Knots = [.. test.Knots], Weights = [.. test.Weights] };
        PointCurveConstraint2d[] attachments = test.Fractions.Length == 0
            ? [new(PointCurveConstraintKind.OnCurve, test.Controls, Curve)]
            : test.Fractions.Select((fraction, index) => new PointCurveConstraint2d(PointCurveConstraintKind.PointAlong,
                test.Controls + index, Curve) { Value = fraction }).ToArray();
        PointConstraint2d[] alignment = test.VerticalTo is { } anchor
            ? [new(PointConstraintKind.Vertical, test.Controls, anchor)] : [];
        var request = new SketchSolveRequest2d(points)
        {
            ControlSplines = new[] { spline },
            PointConstraints = alignment,
            PointCurveConstraints = attachments,
        };
        var result = SketchConstraintSolver.Solve(request);
        var edited = test.Edit is { } edit
            ? SketchConstraintSolver.SolveAfterDimensionEdit(request, result, [new(Attachment, edit.Fraction)])
            : null;

        SketchSolveResult2d? extra = null;
        if (test.ExactIncidence.HasValue)
        {
            points[^1] = points[^1] with { IsFixed = false };
            extra = SketchConstraintSolver.Solve(request with
            {
                PointCurveConstraints = [new(PointCurveConstraintKind.PointAlong, test.Controls, Curve) { Value = SampleFractions[2] }],
            });
        }

        return (result, edited, extra);
    }

    private static async Task AssertPose(SketchSolveResult2d result, double[][] expected, string name)
    {
        await Assert.That(result.Points.Length).IsEqualTo(expected.Length).Because(name);
        for (var index = 0; index < expected.Length; index++)
            await AssertPoint(result.Points[index].Position, expected[index], name);
    }

    private static async Task AssertPoint(Point2d actual, double[] expected, string name)
    {
        await Assert.That(actual.X).IsEqualTo(expected[0]).Within(1e-7).Because(name);
        await Assert.That(actual.Y).IsEqualTo(expected[1]).Within(1e-7).Because(name);
    }

    private sealed record NativePoint(double X, double Y, bool IsFixed);
    private sealed record NativeEdit(double Fraction, bool Succeeded, double[][] Positions);
    private sealed record NativeCase(string Name, NativePoint[] Points, int Controls, int Degree, bool Fixed, bool Periodic,
        double[] Knots, double[] Weights, double[] Fractions, int? VerticalTo, double? ExactIncidence, int? DegreesOfFreedom,
        double[][] Positions, double[][] Measurements, NativeEdit? Edit);
    private sealed record NativeReference(string Commit, NativeCase[] Cases);
}
