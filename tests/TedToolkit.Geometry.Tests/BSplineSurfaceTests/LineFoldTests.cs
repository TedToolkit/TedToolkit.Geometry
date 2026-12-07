namespace TedToolkit.Geometry.Tests.BSplineSurfaceTests;

internal sealed class LineFoldTests
{
    [Test]
    [Arguments(0d)]
    [Arguments(-.0003)]
    [Arguments(.0625)]
    public async Task Should_enclose_the_fold_and_its_gap_independently_of_the_exact_crossings(double height)
    {
        var surface = new BSplineSurface(2, 1, [new(0, 0, .25), new(0, 1, .25), new(.5, 0, -.25), new(.5, 1, -.25),
            new(1, 0, .25), new(1, 1, .25)], [0, 0, 0, 1, 1, 1], [0, 0, 1, 1]);
        var line = new Line3d(new(-1, .5, height), new(2, 0, 0));
        var found = surface.TryEncloseLineFold(line, new(.3, .2, .7, .8), out var fold);
        await Assert.That(found).IsTrue();
        await Assert.That(fold.SurfaceParameters.Contains(new(.5, .5))).IsTrue();
        await Assert.That(fold.FootParameters.Contains(.75)).IsTrue();
        await Assert.That(fold.Distances.Contains(Math.Abs(height))).IsTrue();
        await Assert.That(fold.Distances.Length).IsLessThan(1e-10);
    }

    [Test]
    public async Task Should_enclose_the_pinned_tangent_cylinder_witness_in_a_shifted_chart()
    {
        var native = (await SolidCoreReference.ReadObservations("body_queries", "TEDTOOLKIT_BODY_QUERIES_REFERENCE"))["line-cylinder-tangent"];
        if (!Frame3d.TryCreateFromStep(default, new(0, 0, 1), new(1, 1, 0), out var frame))
            throw new InvalidOperationException("The rotated cylinder chart could not be constructed.");
        var body = BrepPrimitives.CreateCylinder(frame, 5, 20);
        var face = body.Faces.ToArray().Single(f => f.SurfaceLabel is CylinderFaceLabel);
        var station = 5 * (Math.PI / 4);
        var line = new Line3d(new(0, 5, 10), new(1, 0, 0));
        var found = face.Surface.TryEncloseLineFold(line, new(station - .08, 9.75, station + .08, 10.25), out var fold);

        await Assert.That(found).IsTrue();
        await Assert.That(fold.SurfaceParameters.Contains(new(station, 10))).IsTrue();
        await Assert.That(fold.FootParameters.Contains(native[0])).IsTrue();
        await Assert.That(fold.Distances.Max).IsLessThan(1e-4);
    }

    [Test]
    public async Task Should_leave_a_flat_strip_and_a_degenerate_fold_undecided()
    {
        var line = new Line3d(new(-1, .5, 0), new(1, 0, 0));
        var plane = new BSplineSurface(1, 1, [new(0, 0, 0), new(0, 1, 0), new(1, 0, 0), new(1, 1, 0)],
            [0, 0, 1, 1], [0, 0, 1, 1]);
        var controls = Enumerable.Range(0, 5).SelectMany(i => new[] { new Point3d(i * .25, 0, i % 2 == 0 ? .0625 : -.0625),
            new Point3d(i * .25, 1, i % 2 == 0 ? .0625 : -.0625) }).ToArray();
        var quartic = new BSplineSurface(4, 1, controls, [0, 0, 0, 0, 0, 1, 1, 1, 1, 1], [0, 0, 1, 1]);
        var range = new Bounds2d(.3, .2, .7, .8);

        await Assert.That(plane.TryEncloseLineFold(line, range, out _)).IsFalse();
        await Assert.That(quartic.TryEncloseLineFold(line, range, out _)).IsFalse();
    }
}
