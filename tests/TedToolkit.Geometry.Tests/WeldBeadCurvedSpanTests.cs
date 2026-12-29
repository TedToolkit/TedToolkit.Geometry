namespace TedToolkit.Geometry.Tests;

internal sealed class WeldBeadCurvedSpanTests
{
    [Test]
    public async Task Should_join_the_two_spans_across_the_closed_seam_and_keep_an_intervening_span_separate()
    {
        var evaluator = CreateCircularJoint();
        var spans = new ParameterInterval[] { new(0, .24), new(3, 3.1), new(6.08, Math.Tau) };
        var built = evaluator.TryBuildSolids(spans, 2, 2, 0, WeldBeadEnd.Square, WeldBeadEnd.Square, 1e-4,
            out var solids, out var failure);
        await Assert.That(built).IsTrue().Because(failure.ToString());
        await Assert.That(solids.Length).IsEqualTo(2);
        await Assert.That(solids[0].IsManifoldSolid).IsTrue();
        await Assert.That(solids[1].IsManifoldSolid).IsTrue();
        await Assert.That(solids[0].Faces.Length).IsEqualTo(8);
        await Assert.That(solids[1].Faces.Length).IsEqualTo(5);
        const double volumePerRadian = 2 * (5 - 2d / 3);
        var expectedSeamVolume = volumePerRadian * (.24 + Math.Tau - 6.08);
        await Assert.That(solids[0].GetVolume(1e-6)).IsEqualTo(expectedSeamVolume).Within(2e-3);
        await Assert.That(solids[1].GetVolume(1e-6)).IsEqualTo(volumePerRadian * .1).Within(2e-3);
    }

    [Test]
    public async Task Should_merge_touching_spans_and_refuse_overlap_before_returning_any_solid()
    {
        var evaluator = CreateCircularJoint();
        var touching = new ParameterInterval[] { new(.2, .4), new(.4, .6) };
        var merged = evaluator.TryBuildSolids(touching, 2, 2, 0, WeldBeadEnd.Square, WeldBeadEnd.Square, 1e-4,
            out var solids, out var failure);
        await Assert.That(merged).IsTrue().Because(failure.ToString());
        await Assert.That(solids.Length).IsEqualTo(1);
        await Assert.That(solids[0].Faces.Length).IsEqualTo(5);

        var overlap = new ParameterInterval[] { new(.2, .5), new(.4, .6) };
        var accepted = evaluator.TryBuildSolids(overlap, 2, 2, 0, WeldBeadEnd.Square, WeldBeadEnd.Square, 1e-4,
            out var rejected, out failure);
        await Assert.That(accepted).IsFalse();
        await Assert.That(rejected.IsEmpty).IsTrue();
        await Assert.That(failure.Reason).IsEqualTo(WeldBeadStationRefusal.EndZones);
    }

    [Test]
    [Arguments(-1, 0, false)]
    [Arguments(0, 3, true)]
    public async Task Should_reject_an_unknown_end_even_when_the_spans_cover_the_entire_circle(int start, int end, bool split)
    {
        // Empty spans mean the whole circle. Touching halves become the same
        // closed joint before the operation chooses whether to add end caps.
        ParameterInterval[] spans = split ? [new(0, Math.PI), new(Math.PI, Math.Tau)] : [];
        var built = CreateCircularJoint().TryBuildSolids(spans, 2, 2, 0, (WeldBeadEnd)start, (WeldBeadEnd)end,
            1e-4, out var solids, out var failure);
        await Assert.That(built).IsFalse();
        await Assert.That(solids.IsEmpty).IsTrue();
        await Assert.That(failure.Reason).IsEqualTo(WeldBeadStationRefusal.EndZones);
    }

    private static WeldBeadStationEvaluator CreateCircularJoint()
    {
        var cylinder = new CylinderSurface3d(Frame3d.Identity, 5);
        var plane = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        var joint = new CircularArc3d(new(Frame3d.Identity, 5), 0, Math.Tau);
        return new(joint, new(cylinder), new(plane));
    }
}
