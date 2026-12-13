using System.IO.Compression;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class RectangularPocketTwoSetbackChamferTests
{
    /// <summary>Widens the native pocket by 2 mm on the named cap and trims the walls by 1 mm.</summary>
    [Test]
    public async Task Should_chamfer_the_native_pocket_with_two_setbacks_from_the_named_cap()
    {
        // The two-distance and full-depth native rigs carry the same b12 bytes.
        const string fixture = "every-chamfer-pocket-rim-5-full-depth.bodies.json.gz";
        using var file = File.OpenRead(Path.Combine(AppContext.BaseDirectory, "Reference", fixture));
        using var gzip = new GZipStream(file, CompressionMode.Decompress);
        using var archive = JsonDocument.Parse(gzip);
        var input = BrepConverter.FromSolidCoreRecord(archive.RootElement.GetProperty("b12"));
        var snapshot = JsonSerializer.Serialize(input);
        var stock = BrepConverter.ToKernel(input, validateTopology: true);
        var before = BrepConverter.ToRecordWithRadialUses(stock);
        BrepEdgeId[] rims = [new(5), new(7), new(6), new(4)];

        if (!BrepOperations.TryChamferRectangularPocketPerimeter(input, new(0), rims, 2, 1, out var record, out var bevels))
            throw new InvalidOperationException("The archived two-distance pocket bevel should fit the complete rim.");

        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(snapshot);
        await Assert.That(bevels.Length).IsEqualTo(4);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var result = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(result.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(result.IsManifoldSolid).IsTrue();
        await Assert.That(result.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((result.Faces.Length, result.Edges.Length, result.Vertices.Length)).IsEqualTo((15, 32, 20));
        for (var i = 0; i < stock.Faces.Length; i++)
            await Assert.That(JsonSerializer.Serialize(record.Faces[i])).IsEqualTo(JsonSerializer.Serialize(before.Faces[i]));
        foreach (var edge in stock.GetFaceEdgeIds(new(10)))
            await Assert.That(JsonSerializer.Serialize(record.Edges[edge.Index])).IsEqualTo(JsonSerializer.Serialize(before.Edges[edge.Index]));

        BrepFaceId[] walls = [new(7), new(9), new(8), new(6)];
        for (var i = 0; i < walls.Length; i++)
        {
            var wallEdges = result.GetFaceEdgeIds(walls[i]);
            var bevelEdges = result.GetFaceEdgeIds(bevels[i]);
            var shoulderId = wallEdges.Intersect(bevelEdges).Single();
            await Assert.That(bevelEdges.Contains(rims[i])).IsTrue();
            var shoulder = result.GetEdge(shoulderId);
            var first = result.GetVertex(shoulder.StartVertex!.Value).Point;
            var last = result.GetVertex(shoulder.EndVertex!.Value).Point;
            await Assert.That(first.Z).IsEqualTo(9d).Within(1e-10);
            await Assert.That(last.Z).IsEqualTo(9d).Within(1e-10);
            await Assert.That(last.OffsetFrom(first).Length).IsEqualTo(i < 2 ? 30d : 20d).Within(1e-10);
            var rim = result.GetEdge(rims[i]);
            var expandedFirst = result.GetVertex(rim.StartVertex!.Value).Point;
            var expandedLast = result.GetVertex(rim.EndVertex!.Value).Point;
            await Assert.That(expandedFirst.Z).IsEqualTo(10d).Within(1e-10);
            await Assert.That(expandedLast.OffsetFrom(expandedFirst).Length).IsEqualTo(i < 2 ? 34d : 24d).Within(1e-10);
            foreach (var edge in bevelEdges)
                await Assert.That(result.TryBoundEdgeTrimGap(edge, 1e-8, out _)).IsTrue();
        }

        var topCorner = result.GetVertex(new(4)).Point;
        await Assert.That(topCorner.OffsetFrom(new Point3d(47, 8, 10)).Length).IsLessThanOrEqualTo(1e-10);
        var measured = BrepOperations.Measure(record, 1e-9);
        await Assert.That(measured.SurfaceArea).IsEqualTo(7225.495341569977).Within(1e-6);
        await Assert.That(measured.Volume).IsEqualTo(20894.66666666667).Within(1e-6);
        await Assert.That(measured.SurfaceArea).IsEqualTo(6984 + 108 * Math.Sqrt(5)).Within(1e-6);
        await Assert.That(measured.Volume).IsEqualTo(21000 - 100 - 16d / 3).Within(1e-6);

        await Assert.That(BrepOperations.TryChamferRectangularPocketPerimeter(input, new(6), rims, 2, 1,
            out _, out _)).IsFalse();
    }
}
