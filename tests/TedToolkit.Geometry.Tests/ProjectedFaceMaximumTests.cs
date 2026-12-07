namespace TedToolkit.Geometry.Tests;

internal sealed class ProjectedFaceMaximumTests
{
    private static readonly BrepFaceId Face = new(0);
    private static readonly PlaneProjection3d XY = PlaneProjection3d.Parallel(default, new(0, 0, 1));

    [Test]
    [Arguments("plane", .2, .3, 5)]
    [Arguments("zero-slack", .25, .5, -7)]
    [Arguments("tilted", -.3, .4, 2)]
    [Arguments("tie", 0, 0, 1)]
    public async Task Should_certify_the_native_projected_maximum_over_a_planar_rectangle(string name, double x, double y, double z)
    {
        var native = await SolidCoreReference.ReadObservations("projected_face_maximum", "TEDTOOLKIT_PROJECTED_FACE_MAXIMUM_REFERENCE");
        var row = native[name];
        var body = BrepPrimitives.CreatePlanarRectangle(new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0)),
            new(-.5, -.5, .5, .5));
        var projection = name == "tilted" ? PlaneProjection3d.Parallel(new(0, 0, 8), new(0, .6, .8)) : XY;

        await Assert.That(body.TryFindFarthestProjectedPointOnFace(Face, new(x, y, z), projection, out var hit, out var distance)).IsTrue();
        await Assert.That(hit.SurfaceParameters).IsEqualTo(new Point2d(row[0], row[1]));
        await Assert.That(hit.Point).IsEqualTo(new Point3d(row[2], row[3], row[4]));
        await Assert.That(distance.Contains(row[5])).IsTrue();
        await Assert.That(distance.Length).IsLessThan(1e-13);
    }

    [Test]
    public async Task Should_bound_the_interior_of_a_positive_weight_bilinear_sheet()
    {
        var form = new BSplineSurface(1, 1, [new(0, 0, 0), new(0, 2, 1), new(4, 0, 2), new(3, 2, -4)],
            [-1, -1, 3, 3], [1, 1, 5, 5], [1, 4, 2, 8]);
        var body = BrepPrimitives.CreateRectangularSplineSheet(form, null);
        await Assert.That(body.TryFindFarthestProjectedPointOnFace(Face, default, XY, out var hit, out var distance)).IsTrue();
        await Assert.That(hit).IsEqualTo(new BrepFacePoint(new(3, 1), new(4, 0, 2)));
        await Assert.That(distance.Contains(4)).IsTrue();
        var sampledMaximum = 0d;
        for (var i = 0; i <= 20; i++)
        for (var j = 0; j <= 20; j++)
        {
            var point = form.Evaluate(-1 + i / 5d, 1 + j / 5d);
            sampledMaximum = Math.Max(sampledMaximum, double.Hypot(point.X, point.Y));
        }
        await Assert.That(sampledMaximum).IsLessThanOrEqualTo(distance.Max);
    }

    [Test]
    public async Task Should_refuse_unproved_trims_and_nonorthogonal_projection()
    {
        var rectangle = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 1, 1);
        var circle = BrepPrimitives.CreatePlanarCircle(Frame3d.Identity, 1);
        var loop = rectangle.Loops[0].Edges.ToArray();
        // Matching endpoints alone would mistake this inward-bulging trim for a line.
        loop[0] = loop[0] with { ParameterCurve = new BSplineCurve2d(2, [new(0, 0), new(.5, .1), new(1, 0)], [0, 0, 0, 1, 1, 1]) };
        var bowed = new Brep(rectangle.Vertices.ToArray(), rectangle.Edges.ToArray(), [new(loop)], rectangle.Faces.ToArray(),
            rectangle.Shells.ToArray(), rectangle.Regions.ToArray());
        await Assert.That(circle.TryFindFarthestProjectedPointOnFace(Face, default, XY, out _, out _)).IsFalse();
        await Assert.That(bowed.TryFindFarthestProjectedPointOnFace(Face, default, XY, out _, out _)).IsFalse();
        var oblique = PlaneProjection3d.Parallel(default, new(0, 0, 1), new(1, 0, 1));
        await Assert.That(rectangle.TryFindFarthestProjectedPointOnFace(Face, default, oblique, out _, out _)).IsFalse();
    }
}
