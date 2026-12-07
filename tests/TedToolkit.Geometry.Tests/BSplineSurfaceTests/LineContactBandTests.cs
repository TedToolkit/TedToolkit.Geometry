namespace TedToolkit.Geometry.Tests.BSplineSurfaceTests;

internal sealed class LineContactBandTests
{
    private static readonly BSplineSurface Plane = new(1, 1, [new(0, 0, 0), new(0, 1, 0), new(1, 0, 0), new(1, 1, 0)],
        [0, 0, 1, 1], [0, 0, 1, 1]);
    private static readonly Bounds2d Chart = new(0, 0, 1, 1);

    [Test]
    [Arguments(1d)]
    [Arguments(1e170)]
    public async Task Should_exclude_a_clearance_or_retain_a_near_miss_in_the_line_units(double speed)
    {
        var line = new Line3d(new(-1, .5, .002), new(speed, 0, 0));
        var lineRange = new ParameterInterval(1.25 / speed, 1.75 / speed);
        var excluded = Plane.EncloseLineContactBand(line, Chart, lineRange, .001);
        await Assert.That(excluded.IsExcluded).IsTrue();
        await Assert.That(excluded.ExaminedBoxes).IsEqualTo(1);

        var near = Plane.EncloseLineContactBand(line, Chart, lineRange, .003);
        await Assert.That(near.BudgetReached).IsFalse();
        await Assert.That(near.CandidateBoxes.Any(box => box.SurfaceParameters.Contains(new(.5, .5)) &&
            box.FootParameters is { } feet && feet.Contains(1.5 / speed))).IsTrue();
        await Assert.That(near.CandidateBoxes.All(box => box.SurfaceParameters.Min.Y > .49 && box.SurfaceParameters.Max.Y < .51)).IsTrue();
        var beyond = Plane.EncloseLineContactBand(line, Chart, new(2.5 / speed, 3.5 / speed), .003);
        await Assert.That(beyond.IsExcluded).IsTrue();
    }

    [Test]
    public async Task Should_prove_inclusion_for_a_narrow_patch_and_keep_unexamined_boxes_when_out_of_budget()
    {
        var line = new Line3d(new(-1, .5, .002), new(1, 0, 0));
        var narrow = Plane.EncloseLineContactBand(line, new(.4, .4998, .6, .5002), new(1.25, 1.75), .003);
        await Assert.That(narrow.ExaminedBoxes).IsEqualTo(1);
        await Assert.That(narrow.CandidateBoxes.Length).IsEqualTo(1);
        await Assert.That(narrow.CandidateBoxes[0].IsInside).IsTrue();

        var limited = Plane.EncloseLineContactBand(line, Chart, new(1.25, 1.75), .003, boxBudget: 1);
        await Assert.That(limited.ExaminedBoxes).IsEqualTo(1);
        await Assert.That(limited.BudgetReached).IsTrue();
        await Assert.That(limited.CandidateBoxes.Length).IsEqualTo(2);
        await Assert.That(limited.CandidateBoxes.All(box => !box.IsInside && box.FootParameters is null)).IsTrue();
        await Assert.That(limited.CandidateBoxes.Any(box => box.SurfaceParameters.Contains(new(.5, .5)))).IsTrue();
    }
}
