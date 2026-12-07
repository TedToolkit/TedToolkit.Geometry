namespace TedToolkit.Geometry.Tests.Quadrilateral3dTests;

internal sealed class FrameGeometryTests
{
    /// <summary>Compares ordered corners, aspect fit, opposite lifts and a fractional coordinate with SolidCore.</summary>
    [Test]
    public async Task Should_match_native_parallelogram_and_offset_geometry()
    {
        var expected = (await CurvatureSampleReference.Read())["affine-operations-quads"];
        var bl = new Point3d(2, 3, 2);
        var br = new Point3d(6, 3, 2);
        var normal = new Vector3d(0, 0, 1);
        await Assert.That(Quadrilateral3d.TryCreateParallelogram(bl, br, null, normal, .5, out var rectangle)).IsTrue();
        await Assert.That(Quadrilateral3d.TryCreateParallelogram(bl, br, new Point3d(1, 5, 2), normal, .5, out var angled)).IsTrue();
        await Assert.That(Quadrilateral3d.TryCreateParallelogram(bl, br, null, normal, -.5, out var below)).IsTrue();
        var corners = Corners(rectangle).Concat(Corners(angled)).Concat(Corners(below)).SelectMany(p => new[] { p.X, p.Y }).ToArray();
        await Assert.That(corners.SequenceEqual(expected.Take(corners.Length))).IsTrue();

        await Assert.That(rectangle.TryGetAspectFit(.5, out var regularFit)).IsTrue();
        await Assert.That(angled.TryGetAspectFit(.5, out var skewFit)).IsTrue();
        double[] fits = [regularFit.Width, regularFit.IsStretched ? 1 : 0, skewFit.Width, skewFit.IsStretched ? 1 : 0];
        await Assert.That(fits.SequenceEqual(expected.Skip(24).Take(4))).IsTrue();
        await Assert.That(angled.TryOffsetBothSides(.25, out var lifted)).IsTrue();
        var positions = new[] { new Point3d(lifted.Normal.X, lifted.Normal.Y, lifted.Normal.Z) }
            .Concat(Corners(lifted.Front)).Concat(Corners(lifted.Back)).Append(angled.EvaluateParallelogram(.25, .75));
        await Assert.That(positions.SelectMany(p => new[] { p.X, p.Y, p.Z }).SequenceEqual(expected.Skip(28))).IsTrue();
        await Assert.That(lifted.Front.TopRight.Z - lifted.Back.TopRight.Z).IsEqualTo(.5);
    }

    /// <summary>Checks the native no-area threshold for near-collinear sides and a collapsed quadrilateral.</summary>
    [Test]
    public async Task Should_refuse_shape_without_a_reliable_plane()
    {
        var expected = (await CurvatureSampleReference.Read())["affine-operations-invalid"];
        var skinny = Quadrilateral3d.TryCreateParallelogram(default, new(1, 0, 0), new Point3d(2, 1e-8, 0), new(0, 0, 1), 1, out _);
        var collapsed = default(Quadrilateral3d).TryOffsetBothSides(1, out _);
        await Assert.That(skinny).IsEqualTo(expected[6] == 0);
        await Assert.That(collapsed).IsEqualTo(expected[7] == 0);
    }

    private static Point3d[] Corners(Quadrilateral3d quad) => [quad.BottomLeft, quad.BottomRight, quad.TopRight, quad.TopLeft];
}
