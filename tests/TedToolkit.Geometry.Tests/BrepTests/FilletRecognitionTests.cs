namespace TedToolkit.Geometry.Tests.BrepTests;

internal sealed class FilletRecognitionTests
{
    [Test]
    [Arguments("point")]
    [Arguments("line")]
    [Arguments("circular")]
    [Arguments("approximate")]
    [Arguments("cubic")]
    [Arguments("quintic")]
    [Arguments("septic")]
    [Arguments("piecewise")]
    public async Task Should_match_the_native_rib_shape(string name)
    {
        var curve = CreateRib(name);
        var result = curve.RecognizeFilletSection(name == "approximate" ? .0006 : 1e-6);
        await HealingTopologyCases.CompareNumbers([result.Kind.HasValue ? (int)result.Kind.Value : -1,
            result.ChordLength ?? -1, result.CircleRadius ?? 0], await Read(name), name);
    }

    [Test]
    [Arguments("radius")]
    [Arguments("variable")]
    [Arguments("flat")]
    [Arguments("interior-mismatch")]
    [Arguments("crossed-axis")]
    public async Task Should_match_the_native_rib_law_and_radius(string name)
    {
        var surface = CreateSurface(name);
        var axis = name == "crossed-axis" ? SurfaceParameterAxis.V : SurfaceParameterAxis.U;
        var result = surface.RecognizeFillet(axis, 1e-6, includeRadiusRange: name != "crossed-axis");
        var actual = result is { } recognized
            ? new double[] { 1, (int)recognized.Section, (int)recognized.Law, recognized.NormalPointsOutward ? 1 : 0,
                recognized.ConstantRadius ?? -1, recognized.ConstantChordLength ?? -1, recognized.EstimatedRadiusRange?.Min ?? -1,
                recognized.EstimatedRadiusRange?.Max ?? -1 }
            : [0, 9999, 9999, 0, -1, -1, -1, -1];
        await HealingTopologyCases.CompareNumbers(actual, await Read(name), name);
        if (name is "radius" or "flat" or "variable")
        {
            var station = surface.EstimateFilletRadius(axis, .5);
            await HealingTopologyCases.CompareNumbers([station.Radius, station.HasCommonCenter ? 1 : 0], await Read($"{name}-station"), name);
        }
    }

    [Test]
    public async Task Should_reject_invalid_inputs_and_cancel_before_sampling()
    {
        var surface = CreateSurface("radius");
        await Assert.That(() => surface.RecognizeFillet(SurfaceParameterAxis.U, 0)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => surface.EstimateFilletRadius(SurfaceParameterAxis.U, 1.01)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => surface.RecognizeFillet(SurfaceParameterAxis.U, cancellationToken: new(canceled: true)))
            .Throws<OperationCanceledException>();
    }

    private static BSplineCurve CreateRib(string name)
    {
        const double a = .5522847498307936;
        var w = Math.Sqrt(.5);
        return name switch
        {
            "point" => new(1, [new(2, 3, 0), new(2, 3, 0)], [0, 0, 1, 1]),
            "line" => new(1, [default, new(3, 4, 0)], [0, 0, 1, 1]),
            "circular" => new(2, [new(3, 0, 0), new(3, 3, 0), new(0, 3, 0)], [0, 0, 0, 1, 1, 1], [1, w, 1]),
            "approximate" => Bezier([new(1, 0, 0), new(1, a, 0), new(a, 1, 0), new(0, 1, 0)]),
            "cubic" => Bezier([default, new(1, 2, 0), new(3, -1, 1), new(4, 1, 0)]),
            "quintic" => Bezier([default, new(1, 2, 0), new(2, 7, 1), new(3, -4, 0), new(4, -1, 1), new(5, 1, 0)]),
            "septic" => Bezier([default, new(1, 2, 0), new(2, 7, 1), new(3, -4, 0), new(4, 4, 1), new(5, -3, 2), new(6, -1, 1), new(7, 1, 0)]),
            _ => new(1, [default, new(1, 4, 1), new(2, -4, 3), new(5, 0, 0)], [0, 0, .3, .7, 1, 1]),
        };
    }

    private static BSplineCurve Bezier(Point3d[] points) =>
        new(points.Length - 1, points, [.. new double[points.Length], .. Enumerable.Repeat(1d, points.Length)]);

    private static BSplineSurface CreateSurface(string name)
    {
        var w = Math.Sqrt(.5);
        if (name == "flat")
            return new(1, 1, [default, new(0, 3, 0), new(2, 0, 0), new(2, 3, 0)], [0, 0, 1, 1], [0, 0, 1, 1]);
        if (name == "interior-mismatch")
            return new(1, 2, [.. Circle(2, 0), new(2, 0, 2), new(3, 3, 2), new(0, 2, 2), .. Circle(2, 5)],
                [0, 0, .5, 1, 1], [0, 0, 0, 1, 1, 1], [1, w, 1, 1, w, 1, 1, w, 1]);
        return new(1, 2, [.. Circle(name == "variable" ? 1 : 2, 0), .. Circle(2, 5)],
            [0, 0, 1, 1], [0, 0, 0, 1, 1, 1], [1, w, 1, 1, w, 1]);

        static Point3d[] Circle(double r, double z) => [new(r, 0, z), new(r, r, z), new(0, r, z)];
    }

    private static async Task<double[]> Read(string name) =>
        (await SolidCoreReference.ReadObservations("fillet_recognition", "TEDTOOLKIT_FILLET_RECOGNITION_REFERENCE"))[name];
}
