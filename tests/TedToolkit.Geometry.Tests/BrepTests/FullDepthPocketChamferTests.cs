using System.IO.Compression;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.BrepTests;

internal sealed class FullDepthPocketChamferTests
{
    /// <summary>Consumes the pocket walls at full depth while preserving the rectangular floor and its edge clocks.</summary>
    [Test]
    public async Task Should_chamfer_the_entire_native_rectangular_pocket_rim_to_the_floor()
    {
        const string fixture = "every-chamfer-pocket-rim-5-full-depth.bodies.json.gz";
        using var file = File.OpenRead(Path.Combine(AppContext.BaseDirectory, "Reference", fixture));
        using var gzip = new GZipStream(file, CompressionMode.Decompress);
        using var archive = JsonDocument.Parse(gzip);
        var input = BrepConverter.FromSolidCoreRecord(archive.RootElement.GetProperty("b12"));
        var stock = BrepConverter.ToKernel(input, validateTopology: true);
        var before = BrepConverter.ToRecordWithRadialUses(stock);
        var snapshot = JsonSerializer.Serialize(before);
        BrepEdgeId[] selected = [new(5), new(7), new(6), new(4)];

        if (!ExactRoundBuilder.TryInsertOpenChamfers(stock, selected, 5, out var edited, out var bevels))
            throw new InvalidOperationException("The archived 5 mm full-depth chamfer should fit the complete pocket rim.");

        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(stock))).IsEqualTo(snapshot);
        BrepFaceId[] expectedBevels = [new(7), new(9), new(8), new(6)];
        await Assert.That(bevels.SequenceEqual(expectedBevels)).IsTrue();
        var record = BrepConverter.ToRecordWithRadialUses(edited);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var result = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(result.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(result.IsManifoldSolid).IsTrue();
        await Assert.That(result.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((result.Faces.Length, result.Edges.Length, result.Vertices.Length)).IsEqualTo((11, 24, 16));

        for (var i = 1; i <= 5; i++)
            await Assert.That(JsonSerializer.Serialize(record.Faces[i])).IsEqualTo(JsonSerializer.Serialize(before.Faces[i]));
        await Assert.That(JsonSerializer.Serialize(record.Faces[10])).IsEqualTo(JsonSerializer.Serialize(before.Faces[10]));
        await Assert.That(record.Faces[0].Plane).IsEqualTo(before.Faces[0].Plane);
        var floorEdges = result.GetFaceEdgeIds(new(10));
        await Assert.That(floorEdges.Length).IsEqualTo(4);
        foreach (var edge in floorEdges)
            await Assert.That(JsonSerializer.Serialize(record.Edges[edge.Index])).IsEqualTo(JsonSerializer.Serialize(before.Edges[edge.Index]));

        foreach (var bevel in bevels)
        {
            var wall = result.GetFace(bevel).Plane!;
            var normal = wall.AxisU.Cross(wall.AxisV);
            var outOfPlane = Math.Abs(normal.Z) / normal.Length;
            await Assert.That(outOfPlane).IsEqualTo(Math.Sqrt(.5)).Within(1e-12);
            foreach (var edge in result.GetFaceEdgeIds(bevel))
            {
                await Assert.That(result.GetEdge(edge).Interval).IsEqualTo(stock.GetEdge(edge).Interval);
                await Assert.That(result.TryBoundEdgeTrimGap(edge, 1e-8, out _)).IsTrue();
            }
        }

        var corner = result.GetVertex(new(4)).Point;
        await Assert.That(corner.OffsetFrom(new Point3d(50, 5, 10)).Length).IsLessThanOrEqualTo(1e-10);
        var measured = BrepOperations.Measure(record, 1e-9);
        // The b16 rig confirms the volume of the 30×20 to 40×30 pocket frustum.
        await Assert.That(measured.SurfaceArea).IsEqualTo(7048.528137423857).Within(1e-6);
        await Assert.That(measured.Volume).IsEqualTo(19583.333333333336).Within(1e-6);
        await Assert.That(measured.SurfaceArea).IsEqualTo(6200 + 120 * Math.Sqrt(50)).Within(1e-6);
        await Assert.That(measured.Volume).IsEqualTo(24000 - (3000 + 1250 + 500d / 3)).Within(1e-6);
    }
}
