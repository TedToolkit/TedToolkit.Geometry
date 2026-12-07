namespace TedToolkit.Geometry.Tests.CompositeCurve3dTests;

internal sealed class TrimmedOffsetRoundingTests
{
    /// <summary>Checks that uncertain roundoff at the offset distance retains the piece and a proved short distance removes it.</summary>
    [Test]
    public async Task Should_keep_a_large_coordinate_offset_unless_its_clearance_is_proved_too_small()
    {
        const double ordinate = 4000;
        const double distance = .017;
        var original = Request(ordinate);
        var blocker = Request(ordinate - .005);
        var normal = new Vector3d(0, 0, 1);
        var native = (await ProjectedLoopOrientationTests.Reference())["offset-classification"];
        var alone = CompositeCurve3d.CreateTrimmedOffsets([original], normal, distance);
        var together = CompositeCurve3d.CreateTrimmedOffsets([original, blocker], normal, distance);
        await Assert.That(alone.Any(piece => piece.Provenance.CompositeIndex == 0)).IsEqualTo(native[0] != 0);
        await Assert.That(together.Any(piece => piece.Provenance.CompositeIndex == 0)).IsEqualTo(native[1] != 0);
        await Assert.That(together.Any(piece => piece.Provenance.CompositeIndex == 1)).IsTrue();
        var point = alone.Single().Curve.Evaluate(.5);
        await Assert.That(ordinate - point.Y).IsEqualTo(native[2]);
        await Assert.That(ordinate - point.Y).IsLessThan(distance * (1 - 1e-12));
    }

    private static CompositeOffsetRequest Request(double y) =>
        new(new CompositeCurve3d([new(new LineSegment3d(new(0, y, 0), new(2, y, 0)).ToBSplineCurve())]), CurveOffsetSide.Right);
}
