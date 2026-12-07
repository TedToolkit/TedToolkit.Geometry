namespace TedToolkit.Geometry.Tests;

internal sealed class WeldBeadEndFaceTests
{
    private static readonly LineSegment3d Joint = new(new(11, 2, -3), new(111, 2, -3));
    private static readonly Vector3d First = new(0, 1, 0);
    private static readonly Vector3d Second = new(0, 0, 1);

    [Test]
    [Arguments(WeldBeadEnd.Taper, 0d, true)]
    [Arguments(WeldBeadEnd.Taper, .8d, false)]
    [Arguments(WeldBeadEnd.Round, .8d, true)]
    [Arguments(WeldBeadEnd.Round, -.5d, false)]
    public async Task Should_keep_the_two_feet_and_signed_cross_section_at_end_stations(WeldBeadEnd shape,
        double sagitta, bool atStart)
    {
        var section = await CreateSection(sagitta);
        var span = new WeldBeadSpan(.1, .6);
        var planned = section.TryPlanStraightEndZones(100, span, shape, shape, out var zones);
        await Assert.That(planned).IsTrue();
        var ramp = (atStart ? zones[0].Ramp : zones[^1].Ramp)!.Value;
        const double tolerance = 1e-6;
        var built = section.TryCreateStraightEndFace(Joint, First, Second, ramp, out var surface, tolerance);
        await Assert.That(built).IsTrue();
        var form = surface!;
        await Assert.That(form.DomainU).IsEqualTo((Math.Min(ramp.TipParameter, ramp.FullSectionParameter),
            Math.Max(ramp.TipParameter, ramp.FullSectionParameter)));
        await Assert.That(form.Evaluate(ramp.TipParameter, .5).OffsetFrom(Joint.Evaluate(ramp.TipParameter)).Length)
            .IsEqualTo(0).Within(1e-12);

        var middleLeg = 2.5 + sagitta / Math.Sqrt(2);
        double pointTolerance = shape == WeldBeadEnd.Taper ? 1e-11 : tolerance;
        for (var step = 0; step <= 20; step++)
        {
            var parameter = ramp.TipParameter + (ramp.FullSectionParameter - ramp.TipParameter) * step / 20;
            parameter = Math.Clamp(parameter, form.DomainU.Start, form.DomainU.End);
            var leader = ramp.GetLeaderParameter(parameter);
            var scale = ramp.GetSectionShare(leader);
            var root = Joint.Evaluate(leader);
            await Assert.That(form.Evaluate(parameter, 0).OffsetFrom(root.Along(First, 5 * scale)).Length)
                .IsLessThanOrEqualTo(pointTolerance);
            await Assert.That(form.Evaluate(parameter, 1).OffsetFrom(root.Along(Second, 5 * scale)).Length)
                .IsLessThanOrEqualTo(pointTolerance);
            var midpoint = root.Along(First.Add(Second), middleLeg * scale);
            await Assert.That(form.Evaluate(parameter, .5).OffsetFrom(midpoint).Length).IsLessThanOrEqualTo(pointTolerance);
        }
    }

    [Test]
    public async Task Should_refuse_a_wrong_wedge_and_a_degenerate_ramp()
    {
        var section = await CreateSection(.8);
        var valid = new WeldBeadEndRamp(.1, .2, WeldBeadEnd.Round);
        var wrongWedge = section.TryCreateStraightEndFace(Joint, First, First.Add(Second), valid, out var rejected);
        await Assert.That(wrongWedge).IsFalse();
        await Assert.That(rejected).IsNull();

        var empty = new WeldBeadEndRamp(.1, .1, WeldBeadEnd.Taper);
        var degenerate = section.TryCreateStraightEndFace(Joint, First, Second, empty, out rejected);
        await Assert.That(degenerate).IsFalse();
        await Assert.That(rejected).IsNull();
    }

    private static async Task<WeldBeadSection> CreateSection(double sagitta)
    {
        var rails = ChamferSize.FromSetbacks(5, 5).MeasureAt(Math.PI / 2);
        var created = WeldBeadSection.TryCreate(rails, sagitta, out var section, out var failure);
        await Assert.That(created).IsTrue().Because(failure.ToString());
        return section!;
    }
}
