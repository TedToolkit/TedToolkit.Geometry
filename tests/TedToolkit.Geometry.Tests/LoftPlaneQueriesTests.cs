namespace TedToolkit.Geometry.Tests;

internal sealed class LoftPlaneQueriesTests
{
    [Test]
    [Arguments("crossing")]
    [Arguments("tilted")]
    [Arguments("single")]
    public async Task Should_match_native_crossing_and_departure_indices(string scenario)
    {
        var plane = new Plane3d(new(-1, 2, 4), new(0, .6, .8));
        var tolerance = .01;
        Point3d[] points = [Tilt(0, 1), Tilt(1, .004), Tilt(2, -.003), Tilt(3, -2), Tilt(4, 1), Tilt(5, .009), Tilt(6, .2)];
        if (scenario == "crossing")
        {
            plane = new(default, new(0, 0, 1));
            tolerance = 1e-9;
            points = [new(0, 0, 2), new(1, 0, -2), new(2, 0, 0), new(3, 0, 0), new(4, 0, 1), new(5, 0, 0)];
        }
        else if (scenario == "single")
            points = points[..1];
        var departures = plane.FindPolylineDepartures(points, tolerance);
        var native = (await LoftCircleMatchingTests.ReadNative())["polyline-plane-" + scenario];
        await Assert.That(departures.Length).IsEqualTo((int)native[0]);
        for (var i = 0; i < departures.Length; i++)
        {
            var departure = departures[i];
            var offset = 1 + 4 * i;
            await Assert.That(departure.SegmentIndex).IsEqualTo((int)native[offset]);
            var expected = new Point3d(native[offset + 1], native[offset + 2], native[offset + 3]);
            await Assert.That(departure.Point.OffsetFrom(expected).Length).IsLessThan(1e-12);
            await Assert.That(Math.Abs(departure.Point.GetSignedProjection(plane.Origin, plane.Normal))).IsLessThanOrEqualTo(tolerance);
        }
        if (scenario == "crossing")
        {
            await Assert.That(departures.Select(departure => departure.SegmentIndex).ToArray()).IsEquivalentTo(new[] { 0, 3 });
            await Assert.That(departures[0].Point).IsEqualTo(new Point3d(.5, 0, 0));
        }

        static Point3d Tilt(double x, double height) => new(x - 1, 2 + .6 * height, 4 + .8 * height);
    }

    [Test]
    public async Task Should_match_native_orientation_for_parallel_and_turned_sections()
    {
        var x = new Vector3d(1, 0, 0);
        var y = new Vector3d(0, 1, 0);
        var z = new Vector3d(0, 0, 1);
        var reverseZ = z.Scale(-1);
        var middle = new Point3d(-15, 0, 5);
        var next = new Point3d(0, 15, 5);
        var actual = new[]
        {
            Plane3d.SectionsFaceBack(z, default, z, new(3, 0, 10)),
            Plane3d.SectionsFaceBack(z, default, reverseZ, new(3, 0, 10)),
            Plane3d.SectionsFaceBack(z, default, z, new(3, 0, -10)),
            Plane3d.SectionsFaceBack(y, middle, x.Scale(-1), next),
            Plane3d.SectionsFaceBack(y, middle, x, next),
            Plane3d.SectionsFaceBack(z, default, reverseZ, new(5, 0, 0)),
            Plane3d.SectionsFaceBack(z, default, reverseZ, new(0, 0, double.NaN)),
        };
        var native = (await LoftCircleMatchingTests.ReadNative())["loft-section-facing"];
        for (var i = 0; i < actual.Length; i++)
            await Assert.That(actual[i]).IsEqualTo(native[i] == 1);
        await Assert.That(actual[3]).IsTrue();
        await Assert.That(actual[5]).IsFalse();
    }
}
