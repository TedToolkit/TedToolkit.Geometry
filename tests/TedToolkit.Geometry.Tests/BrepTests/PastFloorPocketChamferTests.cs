using System.IO.Compression;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.BrepTests;

internal sealed class PastFloorPocketChamferTests
{
    /// <summary>Cuts a 0.5 mm groove below the native pocket floor and retains the original central floor and rim.</summary>
    [Test]
    public async Task Should_cut_a_groove_when_the_native_pocket_chamfer_passes_the_floor()
    {
        // The 5.5 mm and full-depth native rigs carry the same b12 bytes.
        const string fixture = "every-chamfer-pocket-rim-5-full-depth.bodies.json.gz";
        using var file = File.OpenRead(Path.Combine(AppContext.BaseDirectory, "Reference", fixture));
        using var gzip = new GZipStream(file, CompressionMode.Decompress);
        using var archive = JsonDocument.Parse(gzip);
        var input = BrepConverter.FromSolidCoreRecord(archive.RootElement.GetProperty("b12"));
        var stock = BrepConverter.ToKernel(input, validateTopology: true);
        var before = BrepConverter.ToRecordWithRadialUses(stock);
        var snapshot = JsonSerializer.Serialize(before);
        BrepEdgeId[] rims = [new(5), new(7), new(6), new(4)];
        const double setback = 5.5;

        if (!ExactRoundBuilder.TryInsertOpenChamfers(stock, rims, setback, out var edited, out var bevels))
            throw new InvalidOperationException("The archived 5.5 mm chamfer should cut a groove below the pocket floor.");

        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(stock))).IsEqualTo(snapshot);
        await Assert.That(bevels.Count).IsEqualTo(4);
        var record = BrepConverter.ToRecordWithRadialUses(edited);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var result = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(result.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(result.IsManifoldSolid).IsTrue();
        await Assert.That(result.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((result.Faces.Length, result.Edges.Length, result.Vertices.Length)).IsEqualTo((15, 32, 20));

        for (var i = 0; i <= 5; i++)
            await Assert.That(JsonSerializer.Serialize(record.Faces[i])).IsEqualTo(JsonSerializer.Serialize(before.Faces[i]));
        var floor = new BrepFaceId(10);
        await Assert.That(JsonSerializer.Serialize(record.Faces[floor.Index])).IsEqualTo(JsonSerializer.Serialize(before.Faces[floor.Index]));
        foreach (var loop in result.GetFace(floor).Loops.ToArray())
            await Assert.That(JsonSerializer.Serialize(record.Loops[loop.Index])).IsEqualTo(JsonSerializer.Serialize(before.Loops[loop.Index]));
        foreach (var edge in stock.GetFaceEdgeIds(floor))
            await Assert.That(JsonSerializer.Serialize(record.Edges[edge.Index])).IsEqualTo(JsonSerializer.Serialize(before.Edges[edge.Index]));

        BrepFaceId[] grooveWalls = [new(7), new(9), new(8), new(6)];
        for (var i = 0; i < grooveWalls.Length; i++)
        {
            var originalWall = stock.GetFace(grooveWalls[i]);
            var wall = result.GetFace(grooveWalls[i]);
            var oldPlane = originalWall.Plane!;
            var newPlane = wall.Plane!;
            var oldNormal = oldPlane.AxisU.Cross(oldPlane.AxisV);
            var newNormal = newPlane.AxisU.Cross(newPlane.AxisV);
            await Assert.That(oldNormal.Dot(newNormal) / (oldNormal.Length * newNormal.Length)).IsEqualTo(-1d).Within(1e-12);
            await Assert.That(wall.FirstSideIsReversed).IsEqualTo(originalWall.FirstSideIsReversed);

            var wallEdges = result.GetFaceEdgeIds(grooveWalls[i]);
            var bevelEdges = result.GetFaceEdgeIds(bevels[i]);
            var valley = result.GetEdge(wallEdges.Intersect(bevelEdges).Single());
            await Assert.That(bevelEdges.Contains(rims[i])).IsTrue();
            var first = result.GetVertex(valley.StartVertex!.Value).Point;
            var last = result.GetVertex(valley.EndVertex!.Value).Point;
            await Assert.That(first.Z).IsEqualTo(4.5).Within(1e-10);
            await Assert.That(last.Z).IsEqualTo(4.5).Within(1e-10);
            await Assert.That(last.OffsetFrom(first).Length).IsEqualTo(i < 2 ? 30d : 20d).Within(1e-10);
            foreach (var edge in wallEdges.Concat(bevelEdges).Distinct())
                await Assert.That(result.TryBoundEdgeTrimGap(edge, 1e-8, out _)).IsTrue();
        }

        var corner = result.GetVertex(new(4)).Point;
        await Assert.That(corner.OffsetFrom(new Point3d(50.5, 4.5, 10)).Length).IsLessThanOrEqualTo(1e-10);
        var upright = result.GetEdge(new(18));
        await Assert.That(upright.Interval).IsEqualTo(stock.GetEdge(new(18)).Interval);
        var basis = record.Edges[18].NativeCarrier?.BareLineBasis ??
            throw new InvalidOperationException("The groove upright should retain a native line carrier.");
        await Assert.That(basis.Start.Z).IsEqualTo(5d).Within(1e-10);
        await Assert.That(basis.End.Z).IsEqualTo(4.4).Within(1e-10);

        var measured = BrepOperations.Measure(record, 1e-9);
        await Assert.That(measured.SurfaceArea).IsEqualTo(7127.937300352347).Within(1e-6);
        await Assert.That(measured.Volume).IsEqualTo(19265.666666666668).Within(1e-6);
        var independentArea = 4400 + (2400 - 41 * 31) + 600 + 100 * .5 + 122 * setback * Math.Sqrt(2);
        var independentVolume = 21000 - 50 * setback * setback - 4d / 3 * setback * setback * setback;
        await Assert.That(measured.SurfaceArea).IsEqualTo(independentArea).Within(1e-6);
        await Assert.That(measured.Volume).IsEqualTo(independentVolume).Within(1e-6);
    }
}
