namespace TedToolkit.Geometry.Tests;

internal sealed class CheckLoopTrimClosureTests
{
    /// <summary>Compares lifted trim gaps, local vertex tolerance and a compressed smooth UV bridge with SolidCore.</summary>
    [Test]
    [Arguments(0, 1d, 0d, 0d)]
    [Arguments(1, 1d, 3e-5, 0d)]
    [Arguments(2, 1d, 3e-5, 2.1e-5)]
    [Arguments(3, 1e-5, 1.5, 0d)]
    public async Task Should_match_native_trim_closure(int scenario, double scale, double delta, double vertex)
    {
        var native = (await CurvatureSampleReference.Read())[$"brep-loop-trim-closure-{scenario}"];
        var square = new Bounds2d(0, 0, 10, 10);
        var body = CheckLoopSupportSideTests.MakeRectangle(square, square, scale, delta, 1e-5, vertex);

        var result = body.CheckLoopTrimClosure(new(new(0), false), new(0));

        if (native[0] == 0)
        {
            await Assert.That(result).IsEmpty();
            return;
        }
        var gap = result.Single();
        await Assert.That(native[0]).IsEqualTo(3);
        await Assert.That(gap.Issues).IsEqualTo(BrepLoopTrimGapIssues.SpatialGap);
        await Assert.That(gap.TrimIndex).IsEqualTo(1);
        await Assert.That(gap.SpatialGap!.Value).IsEqualTo(native[1]).Within(1e-12);
        await Assert.That(gap.Tolerance!.Value).IsEqualTo(native[2]).Within(1e-12);
    }

    /// <summary>Accepts the sphere's two pole transitions while preserving both singularity witnesses.</summary>
    [Test]
    public async Task Should_treat_spherical_pole_jumps_as_singular_transitions()
    {
        var native = (await CurvatureSampleReference.Read())["brep-loop-trim-closure-poles"];
        var body = BrepPrimitives.CreateSphere(Frame3d.Identity, 2);
        var check = body.CheckLoopTrimClosure(new(new(0), false), body.Faces[0].Loops[0]);

        await Assert.That(check.Any(report => (report.Issues & BrepLoopTrimGapIssues.AtSingularity) != 0))
            .IsEqualTo(native[0] == 1);
        await Assert.That(check.All(report => report.Issues == BrepLoopTrimGapIssues.AtSingularity)).IsTrue();
    }
}
