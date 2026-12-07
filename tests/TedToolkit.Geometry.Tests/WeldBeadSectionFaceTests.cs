namespace TedToolkit.Geometry.Tests;

internal sealed class WeldBeadSectionFaceTests
{
    [Test]
    [Arguments(WeldBeadEnd.Square, .3d)]
    [Arguments(WeldBeadEnd.Taper, 0d)]
    [Arguments(WeldBeadEnd.Round, -.25d)]
    public async Task Should_fit_the_profile_and_toe_boundaries_on_a_circular_joint(WeldBeadEnd end, double sagitta)
    {
        var plane = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        var cylinder = new CylinderSurface3d(Frame3d.Identity, 5);
        var joint = new CircularArc3d(new(Frame3d.Identity, 5), -.3, .6);
        var evaluator = new WeldBeadStationEvaluator(joint, new(cylinder), new(plane));
        var span = new ParameterInterval(-.3, .6);
        WeldBeadEndRamp? ramp = end == WeldBeadEnd.Square ? null : new(span.Max, span.Min, end);
        const double tolerance = 1e-5;
        var fitted = evaluator.TryFitSectionFace(span, 2, 2, sagitta, tolerance, out var result, out var failure, ramp);
        await Assert.That(fitted).IsTrue().Because(failure.ToString());
        var face = result!;
        await Assert.That(face.MaximumSampleDeviation).IsLessThanOrEqualTo(tolerance);
        for (var i = 0; i <= 24; i++)
        {
            var u = double.Lerp(span.Min, span.Max, i / 24d);
            var parameter = ramp?.GetLeaderParameter(u) ?? u;
            var share = ramp?.GetSectionShare(parameter) ?? 1;
            var radial = new Vector3d(Math.Cos(parameter), Math.Sin(parameter), 0);
            var up = new Vector3d(0, 0, 1);
            var root = joint.Circle.Evaluate(parameter);
            await Assert.That(face.Root.Evaluate(parameter).OffsetFrom(root).Length).IsLessThanOrEqualTo(2 * tolerance);
            await Assert.That(face.FirstToe.Evaluate(u).OffsetFrom(root.Along(up, 2 * share)).Length)
                .IsLessThanOrEqualTo(2 * tolerance);
            await Assert.That(face.SecondToe.Evaluate(u).OffsetFrom(root.Along(radial, -2 * share)).Length)
                .IsLessThanOrEqualTo(2 * tolerance);
            var middle = root.Along(up.Subtract(radial), (1 + sagitta / Math.Sqrt(2)) * share);
            await Assert.That(face.Surface.Evaluate(u, .5).OffsetFrom(middle).Length).IsLessThanOrEqualTo(2 * tolerance);
        }
        if (ramp is { } shape)
            await Assert.That(face.Surface.Evaluate(shape.TipParameter, .5).OffsetFrom(joint.Circle.Evaluate(shape.TipParameter)).Length)
                .IsEqualTo(0).Within(1e-12);
    }
}
