using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class LoftRunPreparationTests
{
    [Test]
    public async Task Should_keep_an_open_corner_and_split_the_other_sections_smooth_authored_run()
    {
        const double w = .7071067811865475244;
        var a = new BSplineCurve(2, [new(2, 0, 4), new(2, 2, 4), new(0, 2, 4)], [0, 0, 0, 1, 1, 1], [1, w, 1]);
        var b = new BSplineCurve(2, [new(0, 2, 4), new(-2, 2, 4), new(-2, 0, 4)], [0, 0, 0, 1, 1, 1], [1, w, 1]);
        var first = Line(new(2, 0, 0), new(0, 2, 0));
        var corner = Line(new(0, 2, 0), new(0, 5, 0));
        var result = BrepOperations.PrepareLoftRuns(
            [new([Record(first), Record(corner)], [false, true]), new([Record(a), Record(b)], [false, true])], closed: false);

        await Assert.That(result.All(section => section.Length == 2)).IsTrue();
        for (var i = 0; i < 2; i++)
        {
            await Assert.That(result[0][i].SourcePieces.SequenceEqual([i])).IsTrue();
            await Assert.That(result[1][i].SourcePieces.SequenceEqual([0, 1])).IsTrue();
            await Assert.That(result[0][i].UnchangedPiece).IsNull();
            await Assert.That(result[1][i].UnchangedPiece).IsNull();
            await Assert.That(result[0][i].Curve.Knots.SequenceEqual(result[1][i].Curve.Knots)).IsTrue();
            var recovered = CurveConverter.ToKernel(result[1][i].Curve);
            await Assert.That(recovered.Evaluate(.5).OffsetFrom((i == 0 ? a : b).Evaluate(.5)).Length).IsLessThan(1e-12);
        }
    }

    [Test]
    public async Task Should_keep_each_closed_loops_run_and_refuse_unequal_closed_counts()
    {
        var lower = new LoftRunSection(
            [.. Triangle(0, 0), .. Triangle(10, 0)], [true, true, true, true, true, true]);
        var upper = new LoftRunSection(
            [.. Triangle(0, 4), .. Triangle(10, 4)], [true, true, true, true, true, true]);
        var result = LoftSectionMatching.PrepareRuns([lower, upper], closed: true);

        await Assert.That(result.All(section => section.Length == 2)).IsTrue();
        foreach (var section in result)
        {
            await Assert.That(section[0].SourcePieces.SequenceEqual([0, 1, 2])).IsTrue();
            await Assert.That(section[1].SourcePieces.SequenceEqual([3, 4, 5])).IsTrue();
            await Assert.That(section.All(run => run.Curve.Evaluate(0) == run.Curve.Evaluate(1))).IsTrue();
        }
        await Assert.That(() => LoftSectionMatching.PrepareRuns([lower, upper with { ContinuesPrevious = [] }], closed: true))
            .Throws<ArgumentException>();
    }

    [Test]
    public async Task Should_split_the_longest_open_run_at_its_parameter_midpoint_until_counts_match()
    {
        var lower = new LoftRunSection([Along(0, 1, 0), Along(1, 11, 0)]);
        var upper = new LoftRunSection([Along(0, 1, 3), Along(1, 3, 3), Along(3, 7, 3), Along(7, 11, 3)]);
        var result = LoftSectionMatching.PrepareRuns([lower, upper], closed: false);
        var expected = new[] { 1d, 6, 8.5, 11 };

        await Assert.That(result[0].Length).IsEqualTo(4);
        await Assert.That(result[0][0].UnchangedPiece).IsEqualTo(0);
        for (var i = 0; i < expected.Length; i++)
        {
            await Assert.That(result[0][i].SourcePieces.SequenceEqual([i == 0 ? 0 : 1])).IsTrue();
            await Assert.That(result[0][i].Curve.Evaluate(1).X).IsEqualTo(expected[i]).Within(1e-12);
            await Assert.That(result[1][i].UnchangedPiece).IsEqualTo(i);
        }
    }

    private static BSplineCurve[] Triangle(double x, double z)
    {
        Point3d a = new(x, 0, z), b = new(x + 3, 0, z), c = new(x, 4, z);
        return [Line(a, b), Line(b, c), Line(c, a)];
    }

    private static BSplineCurve Along(double start, double end, double z) => Line(new(start, 0, z), new(end, 0, z));

    private static BSplineCurve Line(Point3d from, Point3d to) => new LineSegment3d(from, to).ToBSplineCurve();

    private static SplineCurveRecord Record(BSplineCurve curve) => (SplineCurveRecord)CurveConverter.ToRecord(curve);
}
