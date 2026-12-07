namespace TedToolkit.Geometry.Tests;

internal sealed class VolumeMapBoundaryTests
{
    /// <summary>Checks radial exclusion, the primary bend period, and the unbend branch cut against Rust.</summary>
    [Test]
    public async Task Should_match_seam_and_axis_classification()
    {
        const double tolerance = 1e-4;
        var bend = new BendVolume(Frame3d.Identity, 2.5, tolerance);
        var unbend = new UnbendVolume(Frame3d.Identity, 2.5, tolerance);
        Point3d[] points = [new(-3, 0, 2), new(.4 * tolerance, .4 * tolerance, 2), new(3, 0, 2), new(2, 8, 2),
            new(.95 * tolerance, 0, 0)];
        var reference = await CurvatureSampleReference.Read();
        var statuses = reference["volume-map-boundary"];
        for (var i = 0; i < points.Length; i++)
        {
            var (axis, seam) = unbend.GetParameterBoundary(points[i]);
            await Assert.That(bend.ContainsParameters(points[i])).IsEqualTo(statuses[3 * i] == 1);
            await Assert.That(axis).IsEqualTo(statuses[3 * i + 1] == 1);
            await Assert.That(seam).IsEqualTo(statuses[3 * i + 2] == 1);
        }

        var axisPoint = new Point3d(0, 0, 4);
        var guesses = bend.GetInverseParameterGuesses(axisPoint);
        var inverse = reference["volume-map-bend-axis-inverse"];
        await Assert.That(guesses.Single()).IsEqualTo(new Point3d(inverse[1], inverse[2], inverse[3]));
        await Assert.That(bend.ContainsParameters(guesses[0])).IsEqualTo(inverse[0] == 1);
        await Assert.That(unbend.Evaluate(axisPoint)).IsEqualTo(axisPoint);
        Action invalidDerivative = () => unbend.EvaluateWithDerivatives(axisPoint);
        await Assert.That(invalidDerivative).Throws<ArithmeticException>();
    }

    /// <summary>Checks that bend and unbend give inverse model-space maps away from the axis and seam.</summary>
    [Test]
    public async Task Should_unwrap_a_bent_point_in_the_same_frame()
    {
        _ = Frame3d.TryCreate(new(3, -2, 1.5), new(1, 0, 0), new(0, .8, -.6), out var frame);
        var bend = new BendVolume(frame, 1.5);
        var unbend = new UnbendVolume(frame, 1.5);
        var source = frame.ToWorld(new Point3d(3, -1.75, 2));
        await Assert.That(unbend.Map(bend.Map(source)).OffsetFrom(source).Length).IsLessThan(2e-14);
    }
}
