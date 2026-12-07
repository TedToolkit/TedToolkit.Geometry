using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed class SplineStripSheetTests
{
    [Test]
    [Arguments(false, false, 4, 4)]
    [Arguments(true, false, 3, 3)]
    [Arguments(true, true, 2, 2)]
    public async Task Should_represent_collapsed_ends_as_singular_trims(bool startTip, bool endTip, int edges, int vertices)
    {
        var profile = new BSplineCurve(2, [new(startTip ? 0 : 1, 0, -1), new(2, 0, 0), new(endTip ? 0 : 1, 0, 1)],
            [0, 0, 0, 1, 1, 1]);
        var form = BSplineSurface.CreateRevolution(profile, default, new(0, 0, 1), Math.PI / 3).SwapUV();
        var record = BrepConverter.ToRecordWithRadialUses(BrepPrimitives.CreateSplineStripSheet(form, null));
        var sheet = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(sheet.Edges.Length).IsEqualTo(edges);
        await Assert.That(sheet.Vertices.Length).IsEqualTo(vertices);
        await Assert.That(record.Loops.Single().Trims.Count(trim => trim.SingularVertex.HasValue)).IsEqualTo(4 - edges);
        var mesh = BrepTessellator.TessellateAll(record, new BrepTessellationOptions(.02) { RefineSurfaceInterior = true });
        var measured = HollowCylinderTests.MeasureMesh(mesh);
        await Assert.That(measured.InvalidEdges).IsEqualTo(0);
        await Assert.That(measured.Euler).IsEqualTo(1);
    }

    [Test]
    public async Task Should_share_the_seam_of_a_closed_strip()
    {
        var profile = new LineSegment3d(new(2, 0, -1), new(2, 0, 1)).ToBSplineCurve();
        var form = BSplineSurface.CreateRevolution(profile, default, new(0, 0, 1), Math.Tau);
        var record = BrepConverter.ToRecordWithRadialUses(BrepPrimitives.CreateSplineStripSheet(form, null));
        var sheet = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(sheet.Edges.Length).IsEqualTo(3);
        await Assert.That(sheet.Vertices.Length).IsEqualTo(2);
        var uses = sheet.GetRadialEdgeUses(new(2)).ToArray();
        await Assert.That(uses.Length).IsEqualTo(2);
        await Assert.That(uses[0].Face).IsEqualTo(uses[1].Face);
        var mesh = BrepTessellator.TessellateAll(record, new BrepTessellationOptions(.02) { RefineSurfaceInterior = true });
        var measured = HollowCylinderTests.MeasureMesh(mesh);
        await Assert.That(measured.InvalidEdges).IsEqualTo(0);
        await Assert.That(measured.Euler).IsEqualTo(0);
        await Assert.That(measured.OpenEdges).IsEqualTo(mesh.EdgeVertices.Take(2).Sum(rail => rail.Length - 1));
    }
}
