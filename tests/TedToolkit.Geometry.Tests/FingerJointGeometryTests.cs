namespace TedToolkit.Geometry.Tests;

internal sealed class FingerJointGeometryTests
{
    [Test]
    public async Task Should_assign_both_end_fingers_to_the_first_plate_and_expand_the_cutter()
    {
        var pattern = FingerJointGeometry.CreatePattern(new(10, 50), 2, edgeOffset: 3, clearance: .4);
        await Assert.That(pattern.Length).IsEqualTo(5);
        await Assert.That(pattern.Select(part => part.RetainedByFirstPlate).SequenceEqual([true, false, true, false, true])).IsTrue();
        await Assert.That(pattern[0].Span.Min).IsEqualTo(10);
        await Assert.That(pattern[0].Span.Length).IsEqualTo(9.8).Within(1e-12);
        await Assert.That(pattern[3].Span.Length).IsEqualTo(6.8).Within(1e-12);
        await Assert.That(pattern[^1].Span.Max).IsEqualTo(50);

        var plate = new Bounds3d(-2, -4, -8, 50, 4, 8);
        var overlap = new Bounds3d(10, -1, -2, 50, 1, 3);
        var cutter = FingerJointGeometry.GetCutterBounds(pattern[1], plate, overlap, clearance: .4);
        await Assert.That(cutter.Min.X).IsEqualTo(19.6).Within(1e-12);
        await Assert.That(cutter.Max.X).IsEqualTo(26.8).Within(1e-12);
        await Assert.That(cutter.Min.Z).IsEqualTo(-2.2).Within(1e-12);
        await Assert.That(cutter.Max.Z).IsEqualTo(3.2).Within(1e-12);
        await Assert.That(cutter.Size.Y).IsEqualTo(8.000002).Within(1e-12);
    }

    [Test]
    public async Task Should_use_areas_from_both_sides_and_refuse_an_equally_dominant_cross_axis()
    {
        TargetAxes(out var x, out var y, out var z);
        FingerJointFaceSample[] faces = [new(x, 1_000), new(new(-1, 0, 0), 4),
            new(y, 12), new(new(0, -1, 0), 11), new(z, 1), new(new(0, 0, -1), 1)];
        var found = FingerJointGeometry.GetPlateAxis(faces);
        await Assert.That(found).IsEqualTo(new Vector3d(0, -1, 0));

        faces[1] = new(new(-1, 0, 0), 11);
        await Assert.That(FingerJointGeometry.GetPlateAxis(faces)).IsNull();
        await Assert.That(FingerJointGeometry.GetPlateAxis([new(y, 12)])).IsNull();
    }

    [Test]
    public async Task Should_keep_the_joint_line_and_remove_small_skew_from_the_frame()
    {
        TargetAxes(out var x, out var y, out var z);
        await Assert.That(FingerJointGeometry.GetJointDirection(y, z)).IsEqualTo(x);
        await Assert.That(FingerJointGeometry.GetJointDirection(y, new Vector3d(0, 1, 1e-5))).IsNull();
        await Assert.That(FingerJointGeometry.TryCreateFrame(new(2, 3, 4), x, new(.001, 1, 0), out var frame)).IsTrue();
        await Assert.That(frame.Origin).IsEqualTo(new Point3d(2, 3, 4));
        await Assert.That(frame.XAxis.Dot(x)).IsEqualTo(1).Within(1e-12);
        await Assert.That(frame.YAxis.Dot(y)).IsEqualTo(1).Within(1e-12);
        await Assert.That(frame.ZAxis.Dot(z)).IsEqualTo(1).Within(1e-12);
        await Assert.That(FingerJointGeometry.TryCreateFrame(default, x, x, out _)).IsFalse();
    }

    [Test]
    public async Task Should_reject_allowances_that_consume_an_interval()
    {
        await Assert.That(() => FingerJointGeometry.CreatePattern(new(0, 25), 2, clearance: 5))
            .Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => FingerJointGeometry.CreatePattern(new(0, 25), 2, edgeOffset: 12.5))
            .Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => FingerJointGeometry.CreatePattern(new(0, 25), -1))
            .Throws<ArgumentOutOfRangeException>();
    }

    private static void TargetAxes(out Vector3d x, out Vector3d y, out Vector3d z) =>
        (x, y, z) = (new(1, 0, 0), new(0, 1, 0), new(0, 0, 1));
}
