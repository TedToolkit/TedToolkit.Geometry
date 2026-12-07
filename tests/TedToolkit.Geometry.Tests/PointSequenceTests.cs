namespace TedToolkit.Geometry.Tests;

internal sealed class PointSequenceTests
{
    [Test]
    [Arguments("square")]
    [Arguments("open")]
    [Arguments("negative")]
    [Arguments("reversed")]
    [Arguments("closed-repeat")]
    [Arguments("twice")]
    [Arguments("crossed")]
    public async Task Should_match_native_area_and_winding_for_ordered_planar_samples(string name)
    {
        Point3d[] square = [default, new(2, 0, 0), new(2, 2, 0), new(0, 2, 0)];
        var vertices = name switch
        {
            "reversed" => square.Reverse().ToArray(),
            "closed-repeat" => [.. square, square[0]],
            "twice" => [.. square, .. square],
            "crossed" => [square[0], square[2], square[3], square[1]],
            _ => square,
        };
        var normal = name is "open" or "negative" ? (Vector3d?)null : new(0, 0, 3);
        var tolerance = name == "negative" ? -.1 : 1e-9;
        var sequence = new PointSequence3d(vertices, name != "open", tolerance, normal);
        Point3d[] probes = [new(1, 1, 0), new(3, 1, 0), new(1, 0, 0), new(2, 2, 0), new(1, .05, 0), new(1, 1, .1)];
        await Compare(name, sequence, probes);
        await Assert.That(sequence.Tolerance).IsEqualTo(Math.Abs(tolerance));
        if (name == "twice")
            await Assert.That(sequence.Classify(probes[0])).IsEqualTo(PointSequenceLocation.Indeterminate);
    }

    [Test]
    public async Task Should_classify_a_tilted_loop_using_spatial_gap_and_projected_winding()
    {
        var sequence = new PointSequence3d([new(0, 0, 1), new(2, 0, 2), new(2, 2, 3), new(0, 2, 2)],
            true, .05, new(-1, -1, 2));
        Point3d[] probes = [new(1, 1, 2), new(1, -.04, 1.5), new(1, -.1, 1.5), new(1, 1, 2.4), new(1, 1, 3.1)];
        await Compare("tilted", sequence, probes);
        await Assert.That(sequence.Normal.Length).IsEqualTo(1d).Within(1e-14);
    }

    [Test]
    public async Task Should_handle_empty_collapsed_and_collinear_sequences()
    {
        var empty = new PointSequence3d([], true);
        var row = (await CurvatureSampleReference.Read())["point-sequence-empty"];
        await Assert.That(empty.IsClosed).IsEqualTo(row[0] == 1);
        await Assert.That(empty.TryGetSignedArea(out _)).IsFalse();
        await Assert.That(empty.Classify(default)).IsEqualTo((PointSequenceLocation)row[2]);
        await Compare("point", new([new(1, 0, 0)], true, .05), [new(1, 0, 0), new(1.03, 0, 0), default]);
        await Compare("line", new([default, new(1, 0, 0), new(2, 0, 0)], true, .05),
            [new(.5, 0, 0), new(.5, .04, 0), new(.5, .06, 0)]);
    }

    [Test]
    public async Task Should_compute_area_locally_and_copy_the_source_vertices()
    {
        Point3d[] points = [new(1e12, 1e12, 0), new(1e12 + 2, 1e12, 0), new(1e12 + 2, 1e12 + 2, 0), new(1e12, 1e12 + 2, 0)];
        var sequence = new PointSequence3d(points, true, 1e-9, new(0, 0, 1));
        points[2] = default;
        await Assert.That(sequence.TryGetSignedArea(out var area)).IsTrue();
        await Assert.That(area).IsEqualTo(4d);
        await Assert.That(sequence.Classify(new(1e12 + 1, 1e12 + 1, 0))).IsEqualTo(PointSequenceLocation.Inside);

        Point3d[] largeTriangle = [default, new(1e200, 0, 0), new(1e200, 1e200, 0)];
        var projected = PlanarGeometry.SignedPolygonArea(largeTriangle, new(0, 0, 1e-200));
        await Assert.That(projected / 1e200).IsEqualTo(.5).Within(1e-14);
        await Assert.That(new PointSequence3d(largeTriangle, true, planeNormal: new(0, 0, 1)).TryGetSignedArea(out _)).IsFalse();
        Action invalidPoint = () => sequence.Classify(new(double.NaN, 0, 0));
        Action badTolerance = () => new PointSequence3d([], false, double.PositiveInfinity);
        await Assert.That(invalidPoint).Throws<ArgumentException>();
        await Assert.That(badTolerance).Throws<ArgumentOutOfRangeException>();
    }

    private static async Task Compare(string name, PointSequence3d sequence, Point3d[] tests)
    {
        var row = (await CurvatureSampleReference.Read())[$"point-sequence-{name}"];
        await Assert.That(sequence.IsClosed).IsEqualTo(row[0] == 1);
        await Assert.That(sequence.TryGetSignedArea(out var area)).IsTrue();
        await Assert.That(area).IsEqualTo(row[1]).Within(1e-12);
        await Assert.That(tests.Length).IsEqualTo(row.Length - 2);
        for (var i = 0; i < tests.Length; i++)
            await Assert.That(sequence.Classify(tests[i])).IsEqualTo((PointSequenceLocation)row[i + 2]);
    }
}
