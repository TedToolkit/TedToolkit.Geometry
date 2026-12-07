namespace TedToolkit.Geometry.Tests.CertifiedSurfaceExtensionsTests;

internal sealed class ExtendForOffsetTests
{
    /// <summary>Checks the narrow-end width bound and the corrected ruled extension against the fixed native result.</summary>
    [Test]
    [Arguments("constant", .5)]
    [Arguments("narrowing", 11.24)]
    public async Task Should_retry_a_ruled_extension_when_the_rows_narrow(string name, double distance)
    {
        Point3d[] points = name == "narrowing"
            ? [new(20, 4, 30), new(20, 50, 30), new(30, 20, 10), new(30, 40, 10)]
            : [default, new(0, 4, 0), new(3, 0, 0), new(3, 4, 0)];
        var source = new BSplineSurface(1, 1, points, [0, 0, 1, 1], [0, 0, 1, 1]);
        var domain = source.ActiveSurfaceBounds;
        var expected = (await SolidCoreReference.ReadObservations("offset_reach", "TEDTOOLKIT_OFFSET_REACH_REFERENCE"))[name];
        var initial = source.ExtendBoundariesByCertifiedDistance(domain, distance, continuation: CertifiedSurfaceContinuation.Ruled);
        var offset = source.ExtendForOffset(domain, distance);

        await Assert.That(initial.Failure).IsNull();
        await Assert.That(offset.Failure).IsNull();
        await Assert.That(CertifiedSurfaceExtensions.GetShortestOffsetExtension(source, initial)!.Value).IsEqualTo(expected[0]).Within(2e-7);
        await Assert.That(CertifiedSurfaceExtensions.GetShortestOffsetExtension(source, offset)!.Value).IsEqualTo(expected[1]).Within(2e-7);
        await Assert.That(offset.Domain.Min.OffsetFrom(new(expected[2], expected[3])).Length).IsLessThan(2e-7);
        await Assert.That(offset.Domain.Max.OffsetFrom(new(expected[4], expected[5])).Length).IsLessThan(2e-7);
        var before = source.Evaluate(.37, .62);
        var after = offset.Surface.Evaluate(.37, .62);
        await Assert.That(before.OffsetFrom(after).Length).IsLessThan(1e-10);
    }

    /// <summary>Checks identity at a zero margin and correction of widths on the basis of a normal offset.</summary>
    [Test]
    public async Task Should_measure_the_ruled_width_on_the_offset_basis()
    {
        var source = new BSplineSurface(1, 1, [new(20, 4, 30), new(20, 50, 30), new(30, 20, 10), new(30, 40, 10)],
            [0, 0, 1, 1], [0, 0, 1, 1]);
        var offset = new OffsetSurface3d(source, .25);
        var domain = source.ActiveSurfaceBounds;
        await Assert.That(ReferenceEquals(offset, offset.ExtendForOffset(domain, 0).Surface)).IsTrue();
        var grown = offset.ExtendForOffset(domain, 11.24);
        await Assert.That(grown.Failure).IsNull();
        await Assert.That(grown.LengthMeasuredOnBasis).IsTrue();
        await Assert.That(CertifiedSurfaceExtensions.GetShortestOffsetExtension(offset, grown)!.Value).IsEqualTo(11.24).Within(2e-7);
        await Assert.That(((OffsetSurface3d)grown.Surface).Distance).IsEqualTo(.25);
    }
}
