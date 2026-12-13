using System.IO.Compression;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class ConsumedThroughBoreRoundTests
{
    /// <summary>Consumes the archived bore wall, checking both the tangent far opening and the cut past it.</summary>
    [Test]
    [Arguments(10d, 4866.723966036879, 14239.22472761077, 14239.224727846788)]
    [Arguments(12d, 4852.965713575955, 13726.857966324991, 13726.857966844447)]
    public async Task Should_replace_the_entire_through_bore_wall_with_the_round(double radius, double nativeArea,
        double nativeVolume, double analyticVolume)
    {
        const string filename = "every-hole-top-rim-r10-as-deep-as-plate.bodies.json.gz";
        using var file = File.OpenRead(Path.Combine(AppContext.BaseDirectory, "Reference", filename));
        using var gzip = new GZipStream(file, CompressionMode.Decompress);
        using var native = JsonDocument.Parse(gzip);
        var stock = BrepConverter.FromSolidCoreRecord(native.RootElement.GetProperty("b12"));
        var before = BrepConverter.ToKernel(stock, validateTopology: true);
        var snapshot = JsonSerializer.Serialize(stock);
        var selected = new BrepEdgeId(4);
        if (!BrepOperations.TryRoundSelectedEdges(stock, [new(selected, radius)], out var record, out var rounds))
            throw new InvalidOperationException("The round should consume the inner wall.");
        await Assert.That(rounds.AsSpan().SequenceEqual([new BrepFaceId(6)])).IsTrue();
        await Assert.That(JsonSerializer.Serialize(stock)).IsEqualTo(snapshot);
        var result = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(result.IsManifoldSolid).IsTrue();
        await Assert.That(result.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(result.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((result.Faces.Length, result.Edges.Length, result.Vertices.Length)).IsEqualTo((7, 15, 10));
        var torus = (TorusFaceLabel)result.GetFace(new(6)).SurfaceLabel!;
        const double depth = 10;
        var pastBottom = radius > depth;
        var topRadius = 5 + radius;
        var bottomRadius = pastBottom ? 17 - Math.Sqrt(140) : 5;
        await Assert.That((torus.MajorRadius, torus.MinorRadius)).IsEqualTo((topRadius, radius));
        await Assert.That(torus.Frame.Origin.Z).IsEqualTo(depth - radius).Within(1e-10);
        await Assert.That(((Circle3d)result.GetEdge(selected).CurveLabel!).Radius).IsEqualTo(topRadius);
        await Assert.That(((Circle3d)result.GetEdge(new(13)).CurveLabel!).Radius).IsEqualTo(bottomRadius).Within(1e-10);
        var seam = new BrepEdgeId(14);
        await Assert.That(result.GetEdge(seam).Interval).IsEqualTo(new ParameterInterval(1, 11));
        await Assert.That(result.GetRadialEdgeUses(seam).Length).IsEqualTo(2);
        await Assert.That(result.GetRadialEdgeUses(seam)[0].Face).IsEqualTo(new BrepFaceId(6));
        await Assert.That(result.GetRadialEdgeUses(seam)[1].Face).IsEqualTo(new BrepFaceId(6));
        for (var i = 0; i < 6; i++)
        {
            var plane = result.GetFace(new(i)).Plane!;
            var source = before.GetFace(new(i)).Plane!;
            await Assert.That((plane.Origin, plane.AxisU, plane.AxisV)).IsEqualTo((source.Origin, source.AxisU, source.AxisV));
        }
        for (var i = 0; i < result.Edges.Length; i++)
        {
            var old = before.GetEdge(new(i));
            var edge = result.GetEdge(new(i));
            await Assert.That(edge.Interval).IsEqualTo(old.Interval);
            if (i is 4 or 14 || pastBottom && i == 13)
                continue;
            var sample = edge.Interval.Evaluate(.37);
            await Assert.That(edge.Curve.Evaluate(sample).OffsetFrom(old.Curve.Evaluate(sample)).Length).IsLessThanOrEqualTo(1e-10);
        }
        await Assert.That(result.ClassifyPoint(new(28, 20, 9)).Region is { } removed && result.GetRegion(removed).IsExterior).IsTrue();
        await Assert.That(result.ClassifyPoint(new(28, 20, 1)).Region is { } retained && !result.GetRegion(retained).IsVoid).IsTrue();
        var lip = result.ClassifyPoint(new(25.1, 20, .05)).Region;
        await Assert.That(lip.HasValue).IsTrue();
        await Assert.That(result.GetRegion(lip!.Value).IsExterior).IsEqualTo(pastBottom);

        var measurements = BrepOperations.Measure(record, 1e-9);
        await Assert.That(measurements.SurfaceArea).IsEqualTo(nativeArea).Within(1e-5);
        await Assert.That(measurements.Volume).IsEqualTo(nativeVolume).Within(1e-5);
        // Integrate the circular openings and the inward torus only over the two cap heights.
        var angle = Math.Acos((radius - depth) / radius);
        var analyticArea = 4800 - Math.PI * (topRadius * topRadius + bottomRadius * bottomRadius) +
            2 * Math.PI * radius * (topRadius * angle - depth);
        await Assert.That(measurements.SurfaceArea).IsEqualTo(analyticArea).Within(1e-5);
        await Assert.That(measurements.Volume).IsEqualTo(analyticVolume).Within(1e-5);
    }
}
