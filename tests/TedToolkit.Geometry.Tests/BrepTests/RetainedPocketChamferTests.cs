using System.IO.Compression;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.BrepTests;

internal sealed class RetainedPocketChamferTests
{
    /// <summary>Chamfers the native pocket perimeter by 4.9 mm and retains four 0.1 mm wall strips.</summary>
    [Test]
    public async Task Should_hold_the_four_wall_charts_when_the_pocket_chamfer_stops_short()
    {
        // The 4.9 mm and full-depth native rigs carry the same b12 bytes.
        const string fixture = "every-chamfer-pocket-rim-5-full-depth.bodies.json.gz";
        using var file = File.OpenRead(Path.Combine(AppContext.BaseDirectory, "Reference", fixture));
        using var gzip = new GZipStream(file, CompressionMode.Decompress);
        using var archive = JsonDocument.Parse(gzip);
        var input = BrepConverter.FromSolidCoreRecord(archive.RootElement.GetProperty("b12"));
        var stock = BrepConverter.ToKernel(input, validateTopology: true);
        var before = BrepConverter.ToRecordWithRadialUses(stock);
        var snapshot = JsonSerializer.Serialize(before);
        BrepEdgeId[] rims = [new(5), new(7), new(6), new(4)];
        const double setback = 4.9;

        if (!ExactRoundBuilder.TryInsertOpenChamfers(stock, rims, setback, out var edited, out var bevels))
            throw new InvalidOperationException("The archived 4.9 mm chamfer should retain a strip of each pocket wall.");

        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(stock))).IsEqualTo(snapshot);
        await Assert.That(bevels.Count).IsEqualTo(4);
        var record = BrepConverter.ToRecordWithRadialUses(edited);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var result = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(result.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(result.IsManifoldSolid).IsTrue();
        await Assert.That(result.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((result.Faces.Length, result.Edges.Length, result.Vertices.Length)).IsEqualTo((15, 32, 20));

        for (var i = 0; i <= 10; i++)
            await Assert.That(JsonSerializer.Serialize(record.Faces[i])).IsEqualTo(JsonSerializer.Serialize(before.Faces[i]));
        foreach (var edge in stock.GetFaceEdgeIds(new(10)))
            await Assert.That(JsonSerializer.Serialize(record.Edges[edge.Index])).IsEqualTo(JsonSerializer.Serialize(before.Edges[edge.Index]));

        BrepFaceId[] walls = [new(7), new(9), new(8), new(6)];
        for (var i = 0; i < walls.Length; i++)
        {
            var wallEdges = result.GetFaceEdgeIds(walls[i]);
            var bevelEdges = result.GetFaceEdgeIds(bevels[i]);
            var shoulder = wallEdges.Intersect(bevelEdges).Single();
            await Assert.That(bevelEdges.Contains(rims[i])).IsTrue();
            var edge = result.GetEdge(shoulder);
            var first = result.GetVertex(edge.StartVertex!.Value).Point;
            var last = result.GetVertex(edge.EndVertex!.Value).Point;
            await Assert.That(first.Z).IsEqualTo(5.1).Within(1e-10);
            await Assert.That(last.Z).IsEqualTo(5.1).Within(1e-10);
            await Assert.That(last.OffsetFrom(first).Length).IsEqualTo(i < 2 ? 30d : 20d).Within(1e-10);
            foreach (var id in wallEdges.Concat(bevelEdges).Distinct())
                await Assert.That(result.TryBoundEdgeTrimGap(id, 1e-8, out _)).IsTrue();
        }

        var rimCorner = result.GetVertex(new(4)).Point;
        await Assert.That(rimCorner.OffsetFrom(new Point3d(49.9, 5.1, 10)).Length).IsLessThanOrEqualTo(1e-10);
        var upright = result.GetEdge(new(18));
        var beforeUpright = stock.GetEdge(new(18));
        await Assert.That(upright.Interval.Min).IsEqualTo(beforeUpright.Interval.Min);
        await Assert.That(upright.Interval.Max).IsEqualTo(beforeUpright.Interval.Evaluate((5 - setback) / 5));
        await Assert.That(record.Edges[18].NativeCarrier?.BareLineBasis).IsEqualTo(before.Edges[18].NativeCarrier?.BareLineBasis);

        var measured = BrepOperations.Measure(record, 1e-9);
        await Assert.That(measured.SurfaceArea).IsEqualTo(7052.745716093129).Within(1e-6);
        await Assert.That(measured.Volume).IsEqualTo(19642.63466666667).Within(1e-6);
        var openingArea = (30 + 2 * setback) * (20 + 2 * setback);
        var independentArea = 4400 + 2400 - openingArea + 600 + 100 * (5 - setback) +
            (100 + 4 * setback) * setback * Math.Sqrt(2);
        var independentVolume = 24000 - (3000 + 50 * setback * setback + 4d / 3 * setback * setback * setback);
        await Assert.That(measured.SurfaceArea).IsEqualTo(independentArea).Within(1e-6);
        await Assert.That(measured.Volume).IsEqualTo(independentVolume).Within(1e-6);
    }
}
