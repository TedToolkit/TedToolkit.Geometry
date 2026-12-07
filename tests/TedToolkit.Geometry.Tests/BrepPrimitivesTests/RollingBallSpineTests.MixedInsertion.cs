using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Tess;
using static TedToolkit.Geometry.Tests.MixedCornerReference;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed partial class RollingBallSpineTests
{
    [Test]
    [Arguments("", false, 2d, 2d)]
    [Arguments("", true, 2d, 2d)]
    [Arguments("drafted-", false, 2d, 2d)]
    [Arguments("drafted-", true, 2d, 2d)]
    [Arguments("small-", false, .125, .25)]
    [Arguments("small-", true, .125, .25)]
    [Arguments("wide-", false, 5d, 5d)]
    [Arguments("wide-", true, 5d, 5d)]
    public async Task Should_insert_the_native_mixed_round_on_the_original_solid(string prefix, bool rotated,
        double convexRadius, double concaveRadius)
    {
        var native = await ReadNative();
        var settings = native[$"{prefix}ring-settings"];
        var join = Point(settings, 1);
        var (body, frame) = await ReadTangentEndBody(rotated, prefix == "drafted-" ? "drafted-mixed-source.stp" : "tangent-end-source.stp");
        var convex = FindTangentEndEdge(body, frame, join, Point(native[$"{prefix}ring-edge-convex"]));
        var concave = FindTangentEndEdge(body, frame, join, Point(native[$"{prefix}ring-edge-concave"]));
        await Assert.That(ExactRoundBuilder.TryInsertMixedRound(body, new(concave, concaveRadius), new(convex, convexRadius),
            out var inserted)).IsTrue();
        var record = BrepConverter.ToRecordWithRadialUses(inserted!);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var solid = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(solid.IsManifoldSolid).IsTrue();
        await Assert.That(solid.GetMaterialCensus()).IsEqualTo((1, 0));

        var nativeBody = native[$"{prefix}mixed-body"];
        await Assert.That(solid.Faces.Length - body.Faces.Length).IsEqualTo((int)nativeBody[0]);
        await Assert.That(solid.Edges.Length - body.Edges.Length).IsEqualTo((int)nativeBody[1]);
        await Assert.That(solid.Vertices.Length - body.Vertices.Length).IsEqualTo((int)nativeBody[2]);
        var measures = BrepOperations.Measure(record, 1e-9);
        var areaChange = measures.SurfaceArea - body.GetSurfaceArea(1e-9);
        var volumeChange = measures.Volume - body.GetVolume(1e-9);
        // The native marcher uses cumulative chords. The managed trim uses integrated arc length.
        // This affects the two Coons interiors, whose areas are compared separately below.
        var (areaTolerance, volumeTolerance) = prefix switch
        {
            "small-" => (1e-5, 1e-5),
            "wide-" => (2.1e-3, 1e-3),
            _ => (5e-4, 2.5e-4),
        };
        var patchArea = 0d;
        foreach (var i in Enumerable.Range(0, solid.Faces.Length))
            if (solid.Faces[i].SurfaceLabel is MixedCornerFaceLabel)
                patchArea += solid.GetFaceArea(new(i), 1e-9);
        var nativePatchArea = native[$"{prefix}patch-0-area"][0] + native[$"{prefix}patch-1-area"][0];
        await Assert.That(areaChange - patchArea).IsEqualTo(nativeBody[3] - nativePatchArea).Within(2e-5);
        await Assert.That(areaChange).IsEqualTo(nativeBody[3]).Within(areaTolerance);
        await Assert.That(volumeChange).IsEqualTo(nativeBody[4]).Within(volumeTolerance);

        var mesh = BrepTessellator.Tessellate(record, new BrepTessellationOptions(.025));
        var measured = HollowCylinderTests.MeasureMesh(mesh);
        await Assert.That(measured.OpenEdges).IsEqualTo(0);
        await Assert.That(measured.InvalidEdges).IsEqualTo(0);
        await Assert.That(measured.Euler).IsEqualTo(2);
        await Assert.That(ExactRoundBuilder.TryInsertMixedRound(body, new(convex, convexRadius), new(convex, convexRadius),
            out var invalid)).IsFalse();
        await Assert.That(invalid).IsNull();
        await Assert.That(ExactRoundBuilder.TryInsertMixedRound(body, new(convex, 50), new(concave, concaveRadius),
            out var consumed)).IsFalse();
        await Assert.That(consumed).IsNull();

        static Point3d Point(double[] row, int i = 0) => new(row[i], row[i + 1], row[i + 2]);
    }
}
