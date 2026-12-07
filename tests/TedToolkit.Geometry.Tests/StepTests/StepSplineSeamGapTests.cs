using TedToolkit.Geometry.Convert.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepSplineSeamGapTests
{
    [Test]
    public async Task Should_wrap_all_occupied_spans_and_pick_the_widest_remaining_gap()
    {
        var period = new ParameterInterval(0, 4);
        var wrapped = StepGeometryReader.FindSplineSeamGap([new(3.6, 4.4), new(1, 1.5)], period);
        await Assert.That(wrapped!.Value).IsEqualTo(2.55).Within(1e-12);
        var shifted = StepGeometryReader.FindSplineSeamGap([new(7.6, 7.6), new(4.4, 4.4)], period);
        await Assert.That(shifted!.Value).IsEqualTo(2).Within(1e-12);
        var hull = StepGeometryReader.FindSplineSeamGap([new(0, .4), new(.4, 2.2), new(3.6, 4)], period);
        await Assert.That(hull!.Value).IsEqualTo(2.9).Within(1e-12);
    }

    [Test]
    public async Task Should_keep_the_existing_seam_in_a_gap_and_refuse_fully_covered_periods()
    {
        var period = new ParameterInterval(0, 4);
        await Assert.That(StepGeometryReader.FindSplineSeamGap([new(1, 1), new(2, 2), new(3, 3)], period)).IsNull();
        await Assert.That(StepGeometryReader.FindSplineSeamGap([new(.5, 4.5)], period)).IsNull();
        await Assert.That(StepGeometryReader.FindSplineSeamGap([new(0, 2.1), new(2, 4)], period)).IsNull();
        await Assert.That(StepGeometryReader.FindSplineSeamGap([], period)).IsNull();
    }
}
