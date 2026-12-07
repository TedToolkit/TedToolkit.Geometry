namespace TedToolkit.Geometry.Tests;

internal sealed class PlaneHeightTests
{
    [Test]
    public async Task Should_match_native_plane_height_and_section_orientation()
    {
        var native = await SolidCoreReference.ReadObservations("plane_height", "TEDTOOLKIT_PLANE_HEIGHT_REFERENCE");
        var origin = new Point3d(1, 2, 3);
        var x = new Vector3d(1, 0, 0);
        var y = new Vector3d(0, 1, 0);
        var z = new Vector3d(0, 0, 1);
        var down = new Vector3d(0, 0, -1);
        var left = new Vector3d(-1, 0, 0);
        bool[] planes = [At(8, z), At(8, down), At(8 + .5e-6, z), At(8 + 2e-6, z), At(8, x),
            At(8, new(1e-8, 0, 1)), At(double.NaN, z)];
        await Assert.That(planes.SequenceEqual(Array.ConvertAll(native["planes"], value => value == 1))).IsTrue();

        var plane = new Plane3d(new(0, 0, 10), z);
        Point3d[] flat = [new(0, 0, 10), new(1000, 0, 10), new(1000, 1000, 10), new(0, 1000, 10)];
        var tilted = Array.ConvertAll(flat, point => point with { Z = point.Z + 4e-5 * point.Y });
        bool[] faces = [plane.ContainsOrientedFace(z, flat, 1e-3), plane.ContainsOrientedFace(down, flat, 1e-3),
            plane.ContainsOrientedFace(z, [], 1e-3), plane.ContainsOrientedFace(new(0, -4e-5, 1 - 8e-10), tilted, 1e-3),
            plane.Contains(new(5, 5, 10 + 5e-4), 1e-3), plane.Contains(tilted[2], 1e-3)];
        await Assert.That(faces.SequenceEqual(Array.ConvertAll(native["faces"], value => value == 1))).IsTrue();
        await Assert.That(plane.Contains(new(0, 0, double.NaN), 1)).IsFalse();

        var a = new Point3d(-15, 0, 5);
        var b = new Point3d(0, 15, 5);
        bool[] sections = [Plane3d.SectionsFaceBack(y, a, left, b), Plane3d.SectionsFaceBack(y, a, x, b),
            Plane3d.SectionsFaceBack(z, a, left, b), Plane3d.SectionsFaceBack(z, default, down, new(3, 0, 10))];
        await Assert.That(sections.SequenceEqual(Array.ConvertAll(native["sections"], value => value == 1))).IsTrue();

        bool At(double height, Vector3d normal) => new Plane3d(new(9, -4, height), normal).IsAtHeight(origin, z, 5, 1e-6);
    }

    [Test]
    public async Task Should_find_native_departures_in_traversal_order()
    {
        var native = await SolidCoreReference.ReadObservations("plane_height", "TEDTOOLKIT_PLANE_HEIGHT_REFERENCE");
        var expected = native["departures"];
        Point3d[] points = [new(0, 0, 2), new(1, 0, -2), new(2, 0, 0), new(3, 0, 0), new(4, 0, 1), new(5, 0, 0)];
        var plane = new Plane3d(default, new(0, 0, 1));
        var departures = plane.FindPolylineDepartures(points, 1e-9);
        await Assert.That(departures.Length * 4).IsEqualTo(expected.Length);
        for (var i = 0; i < departures.Length; i++)
        {
            var index = 4 * i;
            await Assert.That(departures[i].SegmentIndex).IsEqualTo((int)expected[index]);
            await Assert.That(departures[i].Point).IsEqualTo(new(expected[index + 1], expected[index + 2], expected[index + 3]));
            await Assert.That(plane.Contains(departures[i].Point, 1e-9)).IsTrue();
        }
        await Assert.That(plane.FindPolylineDepartures(points.AsSpan(0, 1), 1e-9)).IsEmpty();
    }
}
