namespace TedToolkit.Geometry.Tests.Frame3dTests;

internal sealed class SolidCoreAxisPlacementTests
{
    [Test]
    public async Task Should_match_native_frame_transforms_alignment_and_reflection()
    {
        var native = await Native();
        await Assert.That(Frame3d.TryCreate(new(1, 2, 3), new(0, 1, 0), new(0, 0, 1), out var from)).IsTrue();
        await Assert.That(Frame3d.TryCreate(new(-5, 1, 2), new(0, 0, 1), new(1, 0, 0), out var to)).IsTrue();
        var point = new Point3d(4, 5, -1);
        var vector = new Vector3d(1, 2, 4);
        await AssertPoint(from.ToWorld(point), native["world-point"]);
        await AssertVector(from.ToWorld(vector), native["world-vector"]);
        await AssertPoint(from.Reflect(point), native["mirror-point"]);
        await AssertVector(from.Reflect(vector), native["mirror-vector"]);
        await Assert.That(from.Reflect(from.Reflect(point))).IsEqualTo(point);
        await AssertFrame(from.Inverse(), native["inverse"]);
        var alignment = Frame3d.CreateAlignment(from, to);
        await AssertFrame(alignment, native["alignment"]);
        await Assert.That(alignment.ToWorld(from.ToWorld(point))).IsEqualTo(to.ToWorld(point));
        var matrix = new double[16];
        from.CopyReflectionMatrixTo(matrix);
        for (var i = 0; i < matrix.Length; i++)
            await Assert.That(matrix[i]).IsEqualTo(native["mirror-matrix"][i]).Within(1e-14);
    }

    [Test]
    public async Task Should_match_native_coaxial_checks_at_both_origins_and_sample_distances()
    {
        var native = await Native();
        var origin = new Point3d(1, 2, 3);
        var up = Frame3d.Identity.Translate(origin.OffsetFrom(default));
        await Assert.That(Frame3d.TryCreate(new(1, 2, 9), new(0, 1, 0), new(1, 0, 0), out var reverse)).IsTrue();
        var offset = up.Translate(new(1e-6, 0, 0));
        var tilt = up.Rotate(origin, new(0, 1, 0), 1e-4);
        bool[] actual =
        [
            up.IsCoaxialWith(reverse, 1e-9, 10),
            up.IsCoaxialWith(offset, 1e-7, 1),
            up.IsCoaxialWith(offset, -1e-5, 1),
            up.IsCoaxialWith(tilt, 5e-4, 1),
            up.IsCoaxialWith(tilt, 5e-4, 10),
            tilt.IsCoaxialWith(up, 5e-4, 10),
        ];
        for (var i = 0; i < actual.Length; i++)
            await Assert.That(actual[i]).IsEqualTo(native["coaxial"][i] == 1d);
    }

    [Test]
    public async Task Should_resolve_a_transverse_offset_when_its_square_underflows_or_overflows()
    {
        var frame = Frame3d.Identity;
        foreach (var size in new[] { 1e-200, 1e200 })
        {
            var offset = frame.Translate(new(size, 0, 0));
            await Assert.That(frame.IsCoaxialWith(offset, .5 * size, 1)).IsFalse();
            await Assert.That(frame.IsCoaxialWith(offset, 2 * size, 1)).IsTrue();
        }
    }

    private static async Task AssertFrame(Frame3d frame, double[] row)
    {
        await AssertPoint(frame.Origin, row);
        await AssertVector(frame.XAxis, row, 3);
        await AssertVector(frame.YAxis, row, 6);
        await AssertVector(frame.ZAxis, row, 9);
    }

    private static Task AssertPoint(Point3d point, double[] row) =>
        AssertVector(point.OffsetFrom(default), row);

    private static async Task AssertVector(Vector3d direction, double[] row, int index = 0) =>
        await Assert.That(direction.Subtract(new(row[index], row[index + 1], row[index + 2])).Length).IsLessThan(1e-14);

    private static Task<IReadOnlyDictionary<string, double[]>> Native() =>
        SolidCoreReference.ReadObservations("axis2_placement", "TEDTOOLKIT_AXIS2_PLACEMENT_REFERENCE");
}
