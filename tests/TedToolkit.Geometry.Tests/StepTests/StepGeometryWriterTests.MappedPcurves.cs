using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed partial class StepGeometryWriterTests
{
    [Test]
    [Arguments(false, "mapped-plane")]
    [Arguments(true, "mapped-revolution")]
    public async Task Should_write_a_spline_pcurve_in_the_written_surface_chart(bool rational, string key)
    {
        double[] knots = [0, 0, 0, 1, 1, 1];
        var mirrored = new Transform3d(new(2, -1, 4), new(-2, 0, 0), new(0, 2, 0), new(0, 0, 2));
        ISurface3d surface = rational
            ? new PlacedRevolutionSurface3d(RevolutionProfile("circle"), default, new(0, 0, 1), mirrored, profileParameterFirst: true)
            : new PlanarSurface3d(new(1, 2, 3), new(2, 0, 0), new(1, 3, 0));
        ICurve2d trim = rational
            ? new HomogeneousBSplineCurve2d(2, [new(new(.2, -.25), 1), new(new(.8, -1.5), 2), new(new(.8, -1.25), 1)], knots)
            : new BSplineCurve2d(2, [new(.2, .25), new(.4, .75), new(.8, 1.25)], knots);
        var data = new StepPart21Writer();
        var writer = new StepGeometryWriter(data);
        var surfaceId = writer.AddSurface(surface, out var map);
        var id = writer.AddParameterCurve(surface, trim);
        var restored = new StepGeometryReader(Parse(data)).ReadParameterCurve(id);
        await Assert.That(restored.SurfaceId).IsEqualTo(surfaceId);
        await Assert.That(restored.DomainStart).IsEqualTo(trim.DomainStart);
        await Assert.That(restored.DomainEnd).IsEqualTo(trim.DomainEnd);
        var spline = (BSplineCurve)restored.EmbeddedCurve;
        await Assert.That(spline.Knots.ToArray()).IsEquivalentTo(knots);
        await Assert.That(spline.Weights.ToArray()).IsEquivalentTo(rational ? new[] { 1d, 2d, 1d } : Array.Empty<double>());

        var rust = await ReadRust("step_pcurves", "TEDTOOLKIT_STEP_PCURVES_SOLIDCORE_REFERENCE");
        var rustSamples = rust[key];
        for (var i = 0; i < rustSamples.Length; i += 6)
        {
            var t = rustSamples[i];
            var (originalUv, originalTangent) = trim.EvaluateWithDerivative(t);
            var expectedUv = map.Map(originalUv);
            var (uv, tangent) = restored.EvaluateWithDerivative(t);
            var (point, du, dv) = restored.Surface.EvaluateWithDerivatives(uv.X, uv.Y);
            var (expected, originalDu, originalDv) = surface.EvaluateWithDerivatives(originalUv.X, originalUv.Y);
            var lift = du.Scale(tangent.X).Add(dv.Scale(tangent.Y));
            await Near(new(uv.X, uv.Y, 0), new(expectedUv.X, expectedUv.Y, 0));
            await Near(new(uv.X, uv.Y, 0), new(rustSamples[i + 1], rustSamples[i + 2], 0));
            await Near(point.OffsetFrom(expected), default);
            await Near(point.OffsetFrom(default), VectorAt(rustSamples, i + 3));
            await Near(lift, originalDu.Scale(originalTangent.X).Add(originalDv.Scale(originalTangent.Y)));
        }
    }

    [Test]
    public async Task Should_match_native_refusal_of_a_zero_pcurve_weight()
    {
        var spline = new HomogeneousBSplineCurve2d(2,
            [new(new(1, 1), 1), new(new(1, 1), 0), new(new(1, 1), 1)], [0, 0, 0, 1, 1, 1]);
        var writer = new StepGeometryWriter(new StepPart21Writer());
        var plane = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        var rust = await ReadRust("step_pcurves", "TEDTOOLKIT_STEP_PCURVES_SOLIDCORE_REFERENCE");
        await Assert.That(rust["mapped-errors"][0]).IsEqualTo(1d);
        await Assert.That(() => writer.AddParameterCurve(plane, spline)).Throws<NotSupportedException>();
    }
}
