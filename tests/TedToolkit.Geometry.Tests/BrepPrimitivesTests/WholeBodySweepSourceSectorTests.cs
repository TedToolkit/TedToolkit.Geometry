using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed class WholeBodySweepSourceSectorTests
{
    [Test]
    public async Task Should_keep_the_native_sectors_where_a_wire_sweeps_through_a_box()
    {
        // SolidCore d8b62e4fedef39826d12e5956c7ebcd4402c23e6, whole_body_sweep.rs::intersect-box-through.
        Point3d start = new(-1, 3, 0), end = new(4, 3, 0);
        var wire = new Brep([new(start), new(end)],
            [new(new LineSegment3d(start, end), new(0, 1), new(0), new(1))], [], [],
            [new(new(0), [], [new(0)])], [new(true, [new(0)])]);
        var profile = BrepPrimitives.CreateBox(Frame3d.Identity, 3, 7, 2);
        var body = BrepStitcher.Compose([profile, wire]);
        await Assert.That(body.TrySweepPlanarBody(new(0, 0, 4), out var swept)).IsTrue();
        var record = BrepConverter.ToRecordWithRadialUses(swept!);
        await Assert.That(record.Faces.Length).IsEqualTo(20);
        await Assert.That(record.Edges.Length).IsEqualTo(46);
        await Assert.That(record.Vertices.Length).IsEqualTo(26);
        await Assert.That(record.Shells.Length).IsEqualTo(1);

        foreach (var x in new[] { 0d, 3d })
        {
            var fullWall = record.Faces.Select((face, index) => (face, index)).Where(entry =>
            {
                var vertices = entry.face.Loops.SelectMany(loop => record.Loops[loop].Trims)
                    .SelectMany(trim => Points(record.Edges[trim.Edge!.Value])).ToArray();
                return vertices.All(point => point.X == x) && vertices.Min(point => point.Y) == 0 &&
                    vertices.Max(point => point.Y) == 7 && vertices.Min(point => point.Z) == 0 &&
                    vertices.Max(point => point.Z) == 4;
            }).ToArray();
            await Assert.That(fullWall.Length).IsEqualTo(1);
            await Assert.That(record.Loops[fullWall[0].face.Loops[0]].Trims.Length).IsEqualTo(8);

            var divider = record.Edges.Where(edge => Points(edge).All(point => point.X == x && point.Y == 3))
                .OrderBy(edge => Points(edge).Min(point => point.Z)).ToArray();
            await Assert.That(divider.Length).IsEqualTo(2);
            await Assert.That(Points(divider[0]).Select(point => point.Z).Order().SequenceEqual([0d, 2d])).IsTrue();
            await Assert.That(Points(divider[1]).Select(point => point.Z).Order().SequenceEqual([2d, 4d])).IsTrue();
            var lowerUses = divider[0].Uses!.Value;
            var upperUses = divider[1].Uses!.Value;
            await Assert.That(lowerUses.Length).IsEqualTo(4);
            await Assert.That(upperUses.Length).IsEqualTo(4);
            await Assert.That(lowerUses.Select(use => use.Face).Distinct().Count()).IsEqualTo(4);
            await Assert.That(upperUses.Select(use => use.Face).Distinct().Count()).IsEqualTo(3);
            await Assert.That(!lowerUses.Any(use => use.Face == fullWall[0].index) &&
                !upperUses.Any(use => use.Face == fullWall[0].index)).IsTrue();
        }

        Coordinate3[] Points(EdgeRecord edge) =>
            [record.Vertices[edge.StartVertex!.Value].Point, record.Vertices[edge.EndVertex!.Value].Point];
    }
}
