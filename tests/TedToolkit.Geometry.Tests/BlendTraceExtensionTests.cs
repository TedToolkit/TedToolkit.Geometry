namespace TedToolkit.Geometry.Tests;

internal sealed class BlendTraceExtensionTests
{
    private static readonly Bounds2d Unit = new(0, 0, 1, 1);

    [Test]
    [Arguments("trace-factor", 0, true, true)]
    [Arguments("trace-both", 40, true, true)]
    [Arguments("trace-no-surface", 40, true, true)]
    [Arguments("trace-across-v", 40, false, true)]
    public async Task Should_scale_reach_by_the_middle_chord_only_on_the_selected_axes(string key, double reach, bool acrossU, bool acrossV)
    {
        ISurface3d? support = key == "trace-no-surface" ? null : new PlanarSurface3d(default, new(10, 0, 0), new(0, 4, 0));
        var result = ExactRoundBuilder.GetBlendTraceExtension(support, Unit, reach, acrossU: acrossU, acrossV: acrossV);
        await MatchPinned(key, result);
    }

    [Test]
    [Arguments("trace-quarter", 90)]
    [Arguments("trace-turnback", 270)]
    [Arguments("trace-closed", 360)]
    public async Task Should_limit_both_ends_of_an_open_turnback_and_keep_closed_directions(string key, int degrees)
    {
        var surface = MakeCylinder(degrees * Math.PI / 180);
        var result = ExactRoundBuilder.GetBlendTraceExtension(surface, Unit, traceReach: 40, extensionFactor: 2);
        await MatchPinned(key, result);
        if (degrees == 270)
        {
            // Both tangent continuations of the 3/4 circle reach (3, -3) at model length 3.
            var speed = surface.EvaluateWithDerivatives(0, .5).DerivativeU.Length;
            await Assert.That(result.X).IsEqualTo(3 / speed).Within(1e-13);
        }
        await Assert.That(result.Y).IsEqualTo(10).Within(1e-13);
    }

    private static async Task MatchPinned(string key, Vector2d result)
    {
        var observations = await SolidCoreReference.ReadObservations("blend_join_gap", "TEDTOOLKIT_BLEND_JOIN_GAP_REFERENCE");
        var expected = observations[key];
        await Assert.That(result.X).IsEqualTo(expected[0]).Within(1e-13);
        await Assert.That(result.Y).IsEqualTo(expected[1]).Within(1e-13);
    }

    private static BSplineSurface MakeCylinder(double sweep)
    {
        var controls = new Point3d[18];
        var weights = new double[18];
        var step = sweep / 8;
        var weight = Math.Cos(step);
        for (var i = 0; i <= 8; i++)
        {
            var middle = i % 2 != 0;
            var r = middle ? 3 / weight : 3;
            var (sine, cosine) = Math.SinCos(i * step);
            controls[2 * i] = new(r * cosine, r * sine, 0);
            controls[2 * i + 1] = new(r * cosine, r * sine, 4);
            weights[2 * i] = weights[2 * i + 1] = middle ? weight : 1;
        }
        return new(2, 1, controls, [0, 0, 0, .25, .25, .5, .5, .75, .75, 1, 1, 1], [0, 0, 1, 1], weights);
    }
}
