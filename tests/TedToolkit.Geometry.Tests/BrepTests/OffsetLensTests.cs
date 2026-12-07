using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class OffsetLensTests
{
    [Test]
    public async Task Should_find_both_neighbors_of_a_two_edge_face_in_a_manifold_solid()
    {
        var solid = BrepPrimitives.CreateLinearSweep(DProfile(), new(0, 0, 1), 3);
        var record = BrepConverter.ToRecordWithRadialUses(solid);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record);

        await Assert.That(body.IsManifoldSolid).IsTrue();
        var lenses = new List<BrepOffsetLens>();
        for (var i = 0; i < body.Faces.Length; i++)
        {
            var face = new BrepFaceId(i);
            if (BrepOperations.GetOffsetLens(record, face) is not { } lens)
                continue;
            lenses.Add(lens);
            await Assert.That(body.GetFaceEdgeIds(lens.First.Neighbor)).Contains(lens.First.Edge);
            await Assert.That(body.GetFaceEdgeIds(lens.Second.Neighbor)).Contains(lens.Second.Edge);
            await Assert.That(lens.First.Neighbor).IsNotEqualTo(lens.Second.Neighbor);
            await Assert.That(lens.Start).IsNotEqualTo(lens.End);
        }
        await Assert.That(lenses.Count).IsEqualTo(2);
    }

    [Test]
    public async Task Should_refuse_a_one_edge_disk_and_a_two_edge_sheet()
    {
        var cylinder = BrepPrimitives.CreateCylinder(Frame3d.Identity, 1, 3);
        var sheet = BrepPrimitives.CreatePlanarFaces([.. DProfile()]);

        await Assert.That(cylinder.GetOffsetLens(new(0))).IsNull();
        await Assert.That(sheet.GetOffsetLens(new(0))).IsNull();
    }

    private static BSplineCurve[] DProfile()
    {
        var arc = new CircularArc3d(new(Frame3d.Identity, 1), 0, Math.PI).ToBSplineCurve();
        var diameter = new LineSegment3d(new(-1, 0, 0), new(1, 0, 0)).ToBSplineCurve();
        return [arc, diameter];
    }
}
