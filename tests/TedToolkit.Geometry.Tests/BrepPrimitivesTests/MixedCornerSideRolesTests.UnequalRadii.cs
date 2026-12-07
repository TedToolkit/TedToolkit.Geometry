using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests;

internal sealed partial class MixedCornerSideRolesTests
{
    [Test]
    [Arguments(2, 5)]
    [Arguments(5, 2)]
    public async Task Should_keep_each_native_mixed_round_radius_on_its_own_source_edge(int crossingRadius, int extendingRadius)
    {
        var (body, roles) = await ReadSharpMixedCorner();
        var fixture = $"radius-{crossingRadius}-{extendingRadius}";
        var (record, observations) = await SolidCoreReference.ReadRecord("mixed_corner_unequal_radii",
            "TEDTOOLKIT_MIXED_CORNER_UNEQUAL_RADII_REFERENCE", $"{fixture}-open");
        var reference = BrepConverter.ToKernel(BrepConverter.FromSolidCoreRecord(record), validateTopology: true);
        var expected = observations[fixture];
        var (crossing, extending) = ReadNotchRoundSupports(crossingRadius, extendingRadius, reverseCharts: true);
        var cut = ExactRoundBuilder.TryCreateMixedCornerOpenShell(body, roles, crossing, extending, out var opening);
        await Assert.That(cut).IsTrue();
        var actual = opening!.Body;
        await Assert.That(actual.Faces.Length).IsEqualTo(reference.Faces.Length);
        await Assert.That(actual.Edges.Length).IsEqualTo(reference.Edges.Length);
        await Assert.That(actual.Vertices.Length).IsEqualTo(reference.Vertices.Length);
        for (var i = 1; i < 13; i += 3)
        {
            var nativeVertex = new Point3d(expected[i], expected[i + 1], expected[i + 2]);
            await Assert.That(actual.Vertices.ToArray().Any(v => v.Point.OffsetFrom(nativeVertex).Length < 1e-6)).IsTrue();
        }
        var a = new BrepEdgeRound(roles.CrossingRound, crossingRadius);
        var b = new BrepEdgeRound(roles.ExtendingRound, extendingRadius);
        for (var order = 0; order < 2; order++)
        {
            var inserted = ExactRoundBuilder.TryInsertMixedRound(body, a, b, out var solid);
            await Assert.That(inserted).IsTrue();
            await Assert.That(solid!.IsManifoldSolid).IsTrue();
            await Assert.That(solid.Faces.Length).IsEqualTo((int)expected[14]);
            await Assert.That(solid.GetVolume()).IsEqualTo(expected[13]).Within(.02);
            (a, b) = (b, a);
        }
    }
}
