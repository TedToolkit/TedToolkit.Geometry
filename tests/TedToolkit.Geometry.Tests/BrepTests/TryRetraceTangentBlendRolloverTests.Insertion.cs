using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests;

internal sealed partial class TryRetraceTangentBlendRolloverTests
{
    [Test]
    [Arguments("forward")]
    [Arguments("opposed-normal")]
    [Arguments("curved-support")]
    public async Task Should_share_one_tangent_cross_section_between_the_two_skinned_pieces(string key)
    {
        var (source, _, offsets, step, crossing) = await Schedule(key);
        var guide = source.GetEdge(offsets.Edge);
        var startsLow = guide.Curve.Evaluate(guide.Interval.Min).X == 0;
        var from = guide.Interval.Evaluate(startsLow ? .1 : .9);
        var to = guide.Interval.Evaluate(startsLow ? .9 : .1);
        await Assert.That(source.TryCreateTangentBlendRolloverSheet(step, offsets, crossing, from, to, out var sheet)).IsTrue().Because(key);
        var strip = sheet!.Body;
        await Assert.That(strip.Faces.Length).IsEqualTo(2);
        await Assert.That(strip.Edges.Length).IsEqualTo(7);
        await Assert.That(strip.Vertices.Length).IsEqualTo(6);
        await Assert.That(strip.GetRadialEdgeUses(sheet.SeamEdge).Length).IsEqualTo(2);
        await Assert.That(strip.GetEdgeSeamNormalAngle(sheet.SeamEdge) ?? double.PositiveInfinity).IsLessThan(1e-5);
        var seam = strip.GetEdge(sheet.SeamEdge);
        var center = crossing.Contacts.OffsetCenter;
        for (var i = 0; i <= 8; i++)
        {
            var sample = seam.Curve.Evaluate(seam.Interval.Evaluate(i / 8d));
            await Assert.That(sample.X).IsEqualTo(center.X).Within(Tolerance);
            await Assert.That(sample.OffsetFrom(center).Length).IsEqualTo(Radius).Within(Tolerance);
        }
        await Assert.That(source.TryCreateTangentBlendRolloverSheet(step, offsets, crossing, to, to, out var absent)).IsFalse();
        await Assert.That(absent).IsNull();
    }

    [Test]
    [Arguments("forward")]
    [Arguments("backward")]
    public async Task Should_trim_and_sew_the_rollover_into_the_same_solid_as_the_pinned_partition(string key)
    {
        var (source, _, offsets, step, crossing) = await Schedule(key);
        var native = (await SolidCoreReference.ReadObservations("tangent_rollover_insertion",
            "TEDTOOLKIT_TANGENT_ROLLOVER_INSERTION_REFERENCE"))[key];
        var guide = source.GetEdge(offsets.Edge);
        var startsLow = guide.Curve.Evaluate(guide.Interval.Min).X == 0;
        var reverse = startsLow == (key == "backward");

        var inserted = source.TryInsertTangentBlendRollover(step, offsets, crossing, out var result, reverseGuide: reverse);

        await Assert.That(inserted).IsTrue().Because(key);
        var record = BrepConverter.ToRecordWithRadialUses(result!);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(body.CheckTopology()).IsEmpty();
        await Assert.That(body.Faces.Length).IsEqualTo((int)native[0]);
        await Assert.That(body.Edges.Length).IsEqualTo((int)native[1]);
        await Assert.That(body.Vertices.Length).IsEqualTo((int)native[2]);
        var measures = BrepOperations.Measure(record, 1e-8);
        await Assert.That(measures.SurfaceArea).IsEqualTo(native[3]).Within(5 * Tolerance);
        await Assert.That(measures.Volume).IsEqualTo(native[4]).Within(5 * Tolerance);
        await Assert.That(body.IsManifoldSolid).IsEqualTo(native[5] == 1);
        var seam = Enumerable.Range(0, body.Edges.Length).Select(i => new BrepEdgeId(i)).Single(id =>
        {
            var p = Point(native, 6 + 4 * 3);
            return body.ClosestPointOnEdge(id, p, Tolerance) is { Distance: <= Tolerance };
        });
        await Assert.That(body.GetRadialEdgeUses(seam).Length).IsEqualTo(2);
        await Assert.That(body.GetEdgeSeamNormalAngle(seam) ?? double.PositiveInfinity).IsLessThan(1e-5);
        for (var i = 0; i <= 8; i++)
            await Assert.That(body.ClosestPointOnEdge(seam, Point(native, 6 + i * 3), Tolerance)!.Value.Distance)
                .IsLessThanOrEqualTo(Tolerance);
        var mesh = HollowCylinderTests.MeasureMesh(BrepTessellator.Tessellate(record, new BrepTessellationOptions(.01)));
        await Assert.That(mesh.OpenEdges).IsEqualTo(0);
        await Assert.That(mesh.InvalidEdges).IsEqualTo(0);
        await Assert.That(mesh.Euler).IsEqualTo(2);
        await Assert.That(source.GetVolume(1e-9)).IsEqualTo(6).Within(Tolerance);
    }
}
