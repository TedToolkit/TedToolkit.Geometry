namespace TedToolkit.Geometry.Tests;

internal sealed class SsiFrameCoordinatesTests
{
    /// <summary>Verifies the vector operations and world, local and direction maps of a translated frame against SSI.</summary>
    [Test]
    public async Task Should_match_the_pinned_spatial_vector_and_frame_arithmetic()
    {
        var expected = (await SplineImplicitFieldTests.ReadObservations())["geom3-frame"];
        var vector = new Vector3d(.35, -1.2, 2.7);
        var other = new Vector3d(-.7, .86, 1.15);
        await Assert.That(Frame3d.TryCreateFromStep(new(-3.25, 1.9, 5.7), new(.36, -.48, .8), new(.8, .6, 0),
            out var frame)).IsTrue();
        await Assert.That(vector.TryGetLengthAndDirection(out var length, out var unit)).IsTrue();
        await Assert.That(vector.Dot(other)).IsEqualTo(expected[0]).Within(2e-14);
        await Assert.That(length).IsEqualTo(expected[1]).Within(2e-14);
        await Assert.That(default(Vector3d).TryGetLengthAndDirection(out var zeroLength, out var zero)).IsFalse();
        await Assert.That(zeroLength).IsEqualTo(0);
        Vector3d[] values =
        [
            vector.Cross(other), unit, zero, vector.Add(other), vector.Subtract(other), vector.Scale(1.25),
            vector.Scale(-1), frame.YAxis, frame.ToLocal(vector.AsPoint()).OffsetFrom(default),
            frame.ToWorld(vector.AsPoint()).OffsetFrom(default), frame.ToWorld(vector),
            frame.ToLocal(frame.ToWorld(other.AsPoint())).OffsetFrom(default),
        ];
        await Assert.That(2 + 3 * values.Length).IsEqualTo(expected.Length);
        for (var i = 0; i < values.Length; i++)
        {
            var at = 2 + 3 * i;
            var reference = new Vector3d(expected[at], expected[at + 1], expected[at + 2]);
            await Assert.That(values[i].Subtract(reference).Length).IsLessThanOrEqualTo(3e-14);
        }
    }
}
