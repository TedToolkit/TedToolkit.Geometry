using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Tess;
using TedToolkit.Geometry.Tests.BrepPrimitivesTests;

namespace TedToolkit.Geometry.Tests;

internal sealed partial class MixedCornerSideRolesTests
{
    [Test]
    [Arguments("half", false)]
    [Arguments("one", true)]
    [Arguments("two", false)]
    [Arguments("four", true)]
    public async Task Should_round_the_native_straight_and_circular_edges_at_a_tangent_side(string name, bool reverseSelection)
    {
        const string fixture = "mixed_corner_tangent_side";
        const string reference = "TEDTOOLKIT_MIXED_CORNER_TANGENT_SIDE_REFERENCE";
        const double tolerance = 1e-7;
        var (source, observations) = await SolidCoreReference.ReadRecord(fixture, reference, "source");
        var body = BrepConverter.ToKernel(BrepConverter.FromSolidCoreRecord(source), validateTopology: true);
        var original = new Point3d(40, -10, 15);
        var corner = Enumerable.Range(0, body.Vertices.Length).Select(i => new BrepVertexId(i))
            .Single(id => body.GetVertex(id).Point.OffsetFrom(original).Length < tolerance);
        var line = EdgeThrough(body, corner, new(20, -10, 15));
        var arc = EdgeThrough(body, corner, new(30, 0, 15));
        var expected = observations[name];
        var radius = expected[0];
        var a = new BrepEdgeRound(line, radius);
        var b = new BrepEdgeRound(arc, radius);
        if (reverseSelection)
            (a, b) = (b, a);
        var inserted = ExactRoundBuilder.TryInsertMixedRound(body, a, b, out var solid);
        await Assert.That(inserted).IsTrue();
        var record = BrepConverter.ToRecordWithRadialUses(solid!);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var reopened = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(reopened.IsManifoldSolid).IsTrue();
        await Assert.That(reopened.Faces.Length).IsEqualTo((int)expected[2]);
        await Assert.That(reopened.Edges.Length).IsEqualTo((int)expected[3]);
        await Assert.That(reopened.Vertices.Length).IsEqualTo((int)expected[4]);
        await Assert.That(reopened.GetVolume()).IsEqualTo(expected[1]).Within(.002);
        await Assert.That(body.GetVertex(corner).Point.OffsetFrom(original).Length).IsLessThan(tolerance);

        if (name is "half" or "four")
        {
            var (native, _) = await SolidCoreReference.ReadRecord(fixture, reference, $"{name}-solid");
            var vertices = reopened.Vertices.ToArray();
            foreach (var vertex in native.GetProperty("vertices").EnumerateArray())
            {
                var at = vertex.GetProperty("point");
                var point = new Point3d(at[0].GetDouble(), at[1].GetDouble(), at[2].GetDouble());
                await Assert.That(vertices.Min(v => v.Point.OffsetFrom(point).Length)).IsLessThan(5e-5).Because($"native vertex {point}");
            }
            var mesh = BrepTessellator.Tessellate(record, new BrepTessellationOptions(.025));
            var measured = HollowCylinderTests.MeasureMesh(mesh);
            await Assert.That(measured.OpenEdges).IsEqualTo(0);
            await Assert.That(measured.InvalidEdges).IsEqualTo(0);
            await Assert.That(measured.Euler).IsEqualTo(2);
        }
    }
}
