using System.Text.Json;
using System.Text.Json.Serialization;

namespace TedToolkit.Geometry.Sketch.Tests.SketchConstraintSolverTests;

internal sealed class CurvePairTests
{
    /// <summary>Compares coupled curve pairs, rank, and reference dimensions with pinned SolidCraft.</summary>
    [Test]
    public async Task Should_match_the_pinned_solidcraft_curve_pair_cases()
    {
        var path = Path.Combine(AppContext.BaseDirectory, "Reference", "curve_pair_constraints.solidcraft.json");
        using var input = File.OpenRead(path);
        var options = new JsonSerializerOptions(JsonSerializerOptions.Web);
        options.Converters.Add(new JsonStringEnumConverter<PointConstraintKind>());
        options.Converters.Add(new JsonStringEnumConverter<PointCurveConstraintKind>());
        options.Converters.Add(new JsonStringEnumConverter<CircleConstraintKind>());
        options.Converters.Add(new JsonStringEnumConverter<ArcConstraintKind>());
        options.Converters.Add(new JsonStringEnumConverter<CurvePairConstraintKind>());
        options.Converters.Add(new JsonStringEnumConverter<SketchCurveKind2d>());
        options.Converters.Add(new JsonStringEnumConverter<RoundGapKind>());
        var reference = JsonSerializer.Deserialize<NativeReference>(input, options)
            ?? throw new InvalidDataException("The native curve-pair reference is empty.");
        await Assert.That(reference.Commit).IsEqualTo("13a6beea21ffc0b256c746c4d794a2e9fa572c89");
        await Assert.That(reference.Cases.Length).IsEqualTo(35);

        foreach (var test in reference.Cases)
        {
            var points = Array.ConvertAll(test.Points, point => new SketchPoint2d(new(point.X, point.Y), point.IsFixed));
            var result = SketchConstraintSolver.Solve(new SketchSolveRequest2d(points)
            {
                Segments = test.Segments,
                Circles = test.Circles,
                Arcs = test.Arcs,
                PointConstraints = test.PointRelations,
                PointCurveConstraints = test.Attachments,
                ArcConstraints = test.ArcDimensions,
                CircleConstraints = test.CircleDimensions,
                CurvePairConstraints = test.Pairs,
            });

            await Assert.That(result.DegreesOfFreedom).IsEqualTo(test.DegreesOfFreedom).Because(test.Name);
            await Assert.That(result.Points.Length).IsEqualTo(test.Positions.Length).Because(test.Name);
            for (var index = 0; index < result.Points.Length; index++)
            {
                var point = result.Points[index].Position;
                await Assert.That(point.X).IsEqualTo(test.Positions[index][0]).Within(1e-7).Because(test.Name);
                await Assert.That(point.Y).IsEqualTo(test.Positions[index][1]).Within(1e-7).Because(test.Name);
            }

            await Assert.That(result.Circles.Length).IsEqualTo(test.Radii.Length).Because(test.Name);
            for (var index = 0; index < result.Circles.Length; index++)
                await Assert.That(result.Circles[index].Radius).IsEqualTo(test.Radii[index]).Within(1e-7).Because(test.Name);

            var measure = test.Measure;
            var actual = measure.Kind switch
            {
                CurvePairConstraintKind.LineRoundDistance =>
                    result.GetLineRoundDistance(measure.First.Index, measure.Second, measure.Inside),
                CurvePairConstraintKind.RoundDistance =>
                    result.GetRoundDistance(measure.First, measure.Second, measure.GapKind),
                CurvePairConstraintKind.SlotOverallLength => result.GetSlotOverallLength(measure.First.Index, measure.Second.Index),
                _ => throw new InvalidDataException($"Unexpected reference measurement {measure.Kind}."),
            };
            await Assert.That(actual).IsEqualTo(test.Measurement).Within(1e-7).Because(test.Name);
        }
    }

    /// <summary>Rejects a slot length at its width when one driven radius applies to both equal caps.</summary>
    [Test]
    public async Task Should_validate_slot_width_from_the_driven_radius_of_equal_caps()
    {
        SketchPoint2d[] points = [new(new(0, 0)), new(new(1, 0)), new(new(0, 1)),
            new(new(8, 0)), new(new(9, 0)), new(new(8, 1))];
        var first = new SketchCurveRef2d(SketchCurveKind2d.Arc, 0);
        var second = new SketchCurveRef2d(SketchCurveKind2d.Arc, 1);

        await Assert.That(() => SketchConstraintSolver.Solve(new SketchSolveRequest2d(points)
        {
            Arcs = new SketchArc2d[] { new(0, 1, 2), new(3, 4, 5) },
            ArcConstraints = new ArcConstraint2d[] { new(ArcConstraintKind.Diameter, 1, 6) },
            CurvePairConstraints = new CurvePairConstraint2d[]
            {
                new(CurvePairConstraintKind.EqualRadius, second, first),
                new(CurvePairConstraintKind.SlotOverallLength, first, second) { Value = 6 },
            },
        })).Throws<ArgumentOutOfRangeException>();
    }

    /// <summary>Refuses a tangent pose with a collapsed circle and keeps the input radius.</summary>
    [Test]
    public async Task Should_refuse_tangency_to_a_collapsed_circle()
    {
        SketchPoint2d[] points = [new(new(-4, 0), true), new(new(4, 0), true), new(new(0, 0), true)];
        var result = SketchConstraintSolver.Solve(new SketchSolveRequest2d(points)
        {
            Segments = new SketchSegment2d[] { new(0, 1) },
            Circles = new SketchCircle2d[] { new(2, 2) },
            CircleConstraints = new CircleConstraint2d[] { new(CircleConstraintKind.Radius, 0) { Value = 0 } },
            CurvePairConstraints = new CurvePairConstraint2d[]
            {
                new(CurvePairConstraintKind.Tangent, new(SketchCurveKind2d.Segment, 0), new(SketchCurveKind2d.Circle, 0)),
            },
        });

        await Assert.That(result.Succeeded).IsFalse();
        await Assert.That(result.Circles[0].Radius).IsEqualTo(2);
    }

    private sealed record NativePoint(double X, double Y, bool IsFixed);

    private sealed record NativeCase(string Name, NativePoint[] Points, SketchSegment2d[] Segments, SketchCircle2d[] Circles,
        SketchArc2d[] Arcs, PointConstraint2d[] PointRelations, PointCurveConstraint2d[] Attachments,
        CircleConstraint2d[] CircleDimensions, ArcConstraint2d[] ArcDimensions, CurvePairConstraint2d[] Pairs,
        int? DegreesOfFreedom, double[][] Positions, double[] Radii, CurvePairConstraint2d Measure, double Measurement);

    private sealed record NativeReference(string Commit, NativeCase[] Cases);
}
