namespace TedToolkit.Geometry.Tests;

internal sealed class BooleanCornerPlacementTests
{
    [Test]
    public async Task Should_balance_faces_at_the_least_largest_gap()
    {
        const double d = 5e-5;
        var candidate = BooleanCornerPlacement.FindCandidate(default, 1e-12, point =>
        {
            var along = (point.X + point.Y) / 2;
            return [new(along, along, point.Z), new(Math.Max(point.X, d), 0, point.Z)];
        }, default);

        var expected = new Point3d(.75 * d, .25 * d, 0);
        await Assert.That(candidate!.Value.OffsetFrom(expected).Length).IsLessThan(1e-12);
        await Assert.That(BooleanCornerPlacement.FindCandidate(default, 1e-12, point => [point, point], default))
            .IsEqualTo(new Point3d());
    }

    [Test]
    [Arguments(true)]
    [Arguments(false)]
    public async Task Should_select_the_support_of_an_acute_or_obtuse_triangle(bool acute)
    {
        const double size = 3e-5;
        Point3d[] feet = [default, new(size, 0, 0), new(size / 2, size * (acute ? Math.Sqrt(3) / 2 : .1), 0)];
        var candidate = BooleanCornerPlacement.FindCandidate(default, 1e-12, _ => feet, default);

        var expected = new Point3d(size / 2, acute ? size / (2 * Math.Sqrt(3)) : 0, 0);
        await Assert.That(candidate!.Value.OffsetFrom(expected).Length).IsLessThan(1e-12);
    }

    [Test]
    public async Task Should_find_the_ball_of_many_feet_with_repeated_face_projections()
    {
        var center = new Point3d(1, 2, 3);
        var feet = Enumerable.Range(0, 20).Select(i =>
        {
            var angle = Math.Tau * i / 20;
            return center.Along(new(Math.Cos(angle), Math.Sin(angle), 0), 2);
        }).Append(center.Along(new(.3, -.2, 0), 1)).Append(center.Along(new(-1, .5, 0), 1)).ToArray();
        await Assert.That(BooleanCornerPlacement.FindEnclosingCenter(feet, 1e-12, default)!.Value.OffsetFrom(center).Length)
            .IsLessThan(1e-9);

        const double size = 1e-5;
        var origin = new Point3d(10, 20, 30);
        Point3d[] distinct = [origin, origin.Along(new(size, 0, 0), 1), origin.Along(new(size / 2, size * Math.Sqrt(3) / 2, 0), 1)];
        var noisy = Enumerable.Range(0, 18).Select(i => distinct[i % 3].Along(new(1, -1, 1), 1e-15 * (i + 1))).ToArray();
        var expected = origin.Along(new(size / 2, size / (2 * Math.Sqrt(3)), 0), 1);
        await Assert.That(BooleanCornerPlacement.FindEnclosingCenter(noisy, 1e-11, default)!.Value.OffsetFrom(expected).Length)
            .IsLessThan(1e-13);
    }

    [Test]
    public async Task Should_include_four_noncoplanar_support_points()
    {
        Point3d[] points = [new(1, 1, 1), new(-1, -1, 1), new(-1, 1, -1), new(1, -1, -1)];
        await Assert.That(BooleanCornerPlacement.FindEnclosingCenter(points, 1e-12, default)).IsEqualTo(new Point3d());
    }

    [Test]
    [Arguments(4e-4, true)]
    [Arguments(6e-4, false)]
    [Arguments(1e-6, false)]
    public async Task Should_only_place_a_closed_body_vertex_when_its_displacement_fits_its_zone(double offset, bool moves)
    {
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 1, 1, 1);
        var vertices = box.Vertices.ToArray();
        var index = Array.FindIndex(vertices, vertex => vertex.Point == default);
        vertices[index] = vertices[index] with { Point = new(offset, 0, 0), Tolerance = 1e-3 };
        var body = new Brep(vertices, box.Edges.ToArray(), box.Loops.ToArray(), box.Faces.ToArray(),
            box.Shells.ToArray(), box.Regions.ToArray());

        var placed = body.PlaceBooleanFaceCorners();

        await Assert.That(ReferenceEquals(placed, body)).IsEqualTo(!moves);
        await Assert.That(placed.Vertices[index].Point.X).IsEqualTo(moves ? 0 : offset).Within(1e-12);
        await Assert.That(body.Vertices[index].Point.X).IsEqualTo(offset);
        await Assert.That(placed.Vertices[index].Tolerance).IsEqualTo(1e-3);
        if (moves)
        {
            await Assert.That(placed.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
            await Assert.That(placed.GetVolume()).IsEqualTo(1).Within(1e-12);
        }
    }
}
