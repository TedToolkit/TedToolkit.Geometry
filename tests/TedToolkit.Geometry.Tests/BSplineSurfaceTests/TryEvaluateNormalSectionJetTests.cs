namespace TedToolkit.Geometry.Tests;

internal sealed class TryEvaluateNormalSectionJetTests
{
    /// <summary>Checks the native section jet on rational spherical or cylindrical supports and two polynomial surfaces.</summary>
    [Test]
    [Arguments("sphere-u", "sphere", .7, .3, 1d, 0d)]
    [Arguments("sphere-v", "sphere", .7, .3, 0d, 1d)]
    [Arguments("sphere-oblique", "sphere", .7, .3, 1d, .5)]
    [Arguments("cylinder-u", "cylinder", .65, .4, 1d, 0d)]
    [Arguments("cylinder-v", "cylinder", .65, .4, 0d, 1d)]
    [Arguments("cylinder-oblique", "cylinder", .65, .4, 1d, .5)]
    [Arguments("graph", "graph", 0d, .5, 1d, 0d)]
    [Arguments("graph-backward", "graph", 0d, .5, -1d, 0d)]
    [Arguments("saddle", "saddle", .35, .6, 1d, .5)]
    public async Task Should_match_the_pinned_arc_length_derivatives(string name, string support, double u, double v,
        double alongU, double alongV)
    {
        var surface = support switch
        {
            "sphere" => SurfaceOfRevolution3d.CreateSphere(Frame3d.Identity, 4).ToBSplineSurface(),
            "cylinder" => SurfaceOfRevolution3d.CreateBoundedCylinder(Frame3d.Identity, 5, 5).ToBSplineSurface(),
            "graph" => SeamContinuityReference.Graph([0, 0, 0, 1d / 24, .25]),
            _ => FacePointGeometryReference.Saddle().GetFace(new(0)).NurbsForm,
        };
        var (_, du, dv) = surface.EvaluateWithDerivatives(u, v);
        await Assert.That(du.TryGetLengthAndDirection(out _, out var uDirection)).IsTrue();
        await Assert.That(dv.TryGetLengthAndDirection(out _, out var vDirection)).IsTrue();
        var direction = uDirection.Scale(alongU).Add(vDirection.Scale(alongV));
        var expected = (await CurvatureSampleReference.Read())[$"section-{name}"];
        await Assert.That(surface.TryEvaluateNormalSectionJet(u, v, direction, out var jet)).IsEqualTo(expected[0] == 1);
        await Assert.That(jet.Curvature).IsEqualTo(expected[1]).Within(1e-10);
        await Assert.That(jet.CurvatureChange).IsEqualTo(expected[2]).Within(1e-10);
        await Assert.That(jet.CurvatureChangeRate).IsEqualTo(expected[3]).Within(1e-10);
    }

    /// <summary>Checks that a surface with a vanishing V derivative has no normal section jet.</summary>
    [Test]
    public async Task Should_reject_a_singular_tangent_plane()
    {
        var surface = new BSplineSurface(1, 1, [default, default, new(1, 0, 0), new(1, 0, 0)], [0, 0, 1, 1], [0, 0, 1, 1]);
        var expected = (await CurvatureSampleReference.Read())["section-degenerate"].Single();
        await Assert.That(surface.TryEvaluateNormalSectionJet(.5, .5, new(1, 0, 0), out _)).IsEqualTo(expected == 1);
    }
}
