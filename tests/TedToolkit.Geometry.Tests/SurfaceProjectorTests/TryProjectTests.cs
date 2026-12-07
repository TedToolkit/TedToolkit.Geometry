namespace TedToolkit.Geometry.Tests.SurfaceProjectorTests;

internal sealed class TryProjectTests
{
    /// <summary>Ports SolidCore's projection of four points to a revolved cylinder and rejection outside tolerance.</summary>
    [Test]
    public async Task Should_recover_the_revolved_line_parameters()
    {
        var rust = await ReadSolidCore();
        var revolution = new PlacedRevolutionSurface3d(new LineSegment3d(new(3, 0, 0), new(3, 0, 4)),
            default, new(0, 0, 1), Transform3d.Identity, profileParameterFirst: true);
        var projector = new SurfaceProjector(revolution);
        Point2d[] parameters = [new(.1, .2), new(.5, 3), new(.9, 6), new(0, 1)];
        for (var i = 0; i < parameters.Length; i++)
        {
            var key = $"revolution-{i}";
            var uv = parameters[i];
            var target = new Point3d(3 * Math.Cos(uv.Y), 3 * Math.Sin(uv.Y), 4 * uv.X);
            await Assert.That(projector.TryProject(target, out var projection, 1e-9)).IsTrue().Because(key);
            await GeometryAssert.Close(projection.Parameters.X, uv.X, $"{key} axial parameter");
            await GeometryAssert.Close(projection.Parameters.Y, uv.Y, $"{key} sweep angle");
            await AssertRust(projection, rust[key], key);
        }

        await Assert.That(rust["outside-limit"].Single()).IsEqualTo(0);
        await Assert.That(projector.TryProject(new(5, 0, 1), out var refused, 1e-3)).IsFalse();
        await Assert.That(refused).IsEqualTo(default(SurfaceProjection));
    }

    /// <summary>Verifies closed-form analytic projections, distance acceptance, and the free angle at a pole.</summary>
    [Test]
    public async Task Should_project_analytic_points_with_their_original_parameterization()
    {
        var rust = await ReadSolidCore();
        (string Key, ISurface3d Surface, Point2d? Hint)[] cases =
        [
            ("plane", new PlanarSurface3d(new(0, 0, 1), new(2, 0, 0), new(1, 1, 0)), null),
            ("cylinder", new CylinderSurface3d(Frame3d.Identity, 3), null),
            ("cone", new ConeSurface3d(Frame3d.Identity, 2, .3), null),
            ("sphere-pole", new SphereSurface3d(Frame3d.Identity, 2), new(1.3, 0)),
            ("torus", new TorusSurface3d(Frame3d.Identity, 5, 1, .5), null),
        ];
        foreach (var (key, surface, hint) in cases)
        {
            var row = rust[key];
            var target = new Point3d(row[0], row[1], row[2]);
            var projector = new SurfaceProjector(surface);
            await Assert.That(projector.TryProject(target, out var projection, hint: hint)).IsTrue().Because(key);
            await AssertRust(projection, row, key);
            var (_, du, dv) = surface.EvaluateWithDerivatives(projection.Parameters.X, projection.Parameters.Y);
            var offset = new Vector3d(target.X - projection.Point.X, target.Y - projection.Point.Y, target.Z - projection.Point.Z);
            await GeometryAssert.Close(Dot(offset, du), 0, $"{key} connector normal to U");
            await GeometryAssert.Close(Dot(offset, dv), 0, $"{key} connector normal to V");
            await Assert.That(projector.TryProject(target, out _, projection.Distance * .5, hint)).IsFalse().Because(key);
        }
    }

    /// <summary>Verifies periodic hints return evaluable parameters and a zero-weight seed can fall back to the grid.</summary>
    [Test]
    public async Task Should_wrap_spline_hints_and_skip_singular_samples()
    {
        Point3d[] rail = [new(2, 0, 0), new(0, 2, 0), new(-2, 0, 0), new(0, -2, 0), new(2, 0, 0)];
        Point3d[] net = [.. rail.SelectMany(point => new[] { point, point with { Z = 3 } })];
        double[] knotsU = [0, 0, .25, .5, .75, 1, 1];
        double[] knotsV = [0, 0, 1, 1];
        ISurface3d[] splines =
        [
            new BSplineSurface(1, 1, net, knotsU, knotsV),
            new HomogeneousBSplineSurface(1, 1, net.Select(point => HomogeneousPoint3d.FromCartesian(point)).ToArray(), knotsU, knotsV),
        ];
        foreach (var spline in splines)
        {
            var target = spline.Evaluate(.125, .4);
            var projector = new SurfaceProjector(spline);
            await Assert.That(projector.TryProject(target, out var projection, 1e-10, new(2.125, .4))).IsTrue();
            await Assert.That(projection.Parameters).IsEqualTo(new Point2d(.125, .4));
            await Assert.That(projection.Point).IsEqualTo(target);
        }

        var singular = new HomogeneousBSplineSurface(1, 1,
            [new(default, 0), new(new(0, 1, 0), 1), new(new(1, 0, 0), 1), new(new(1, 1, 0), 1)],
            [0, 0, 1, 1], [0, 0, 1, 1]);
        var site = singular.Evaluate(.7, .6);
        await Assert.That(new SurfaceProjector(singular).TryProject(site, out var recovered, 1e-9, default(Point2d))).IsTrue();
        await GeometryAssert.Close(recovered.Point.X, site.X, "fallback projection X");
        await GeometryAssert.Close(recovered.Point.Y, site.Y, "fallback projection Y");
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadSolidCore() =>
        SolidCoreReference.ReadObservations("surface_projection", "TEDTOOLKIT_SURFACE_PROJECTION_SOLIDCORE_REFERENCE");

    private static async Task AssertRust(SurfaceProjection projection, double[] row, string detail)
    {
        double[] actual = [projection.Parameters.X, projection.Parameters.Y,
            projection.Point.X, projection.Point.Y, projection.Point.Z, projection.Distance];
        for (var i = 0; i < actual.Length; i++)
            await GeometryAssert.Close(actual[i], row[i + 3], $"{detail} SolidCore component {i}");
    }
    private static double Dot(Vector3d first, Vector3d second) =>
        first.X * second.X + first.Y * second.Y + first.Z * second.Z;
}
