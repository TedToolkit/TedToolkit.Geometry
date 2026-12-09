using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class SelectedBoxCornerFitRefusalTests
{
    private const string Stem = "477-fillet-cube-corner-rounds-as-wide-as-faces-";

    /// <summary>Rounds the pinned cube corner at the native retry radius and preserves its three cylinders and spherical patch.</summary>
    [Test]
    public async Task Should_round_the_complete_corner_at_the_native_retry_radius()
    {
        const string nativeHash = "4BF74A7931C565572BF8E45C43BC0FBE779706DA46286535DB20660AF7BF1564";
        var reference = Path.Combine(AppContext.BaseDirectory, "Reference");
        var native = await File.ReadAllBytesAsync(Path.Combine(reference, Stem + "reduce-fit.json"));
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(native))).IsEqualTo(nativeHash);
        using var fixture = JsonDocument.Parse(native);
        var calls = fixture.RootElement.GetProperty("calls");
        var parameters = calls[calls.GetArrayLength() - 1].GetProperty("params");
        var picks = parameters.GetProperty("edges").GetProperty("picked");
        var sizes = parameters.GetProperty("sizes");
        var rounds = new BrepEdgeRound[picks.GetArrayLength()];
        for (var i = 0; i < rounds.Length; i++)
            rounds[i] = new(new(picks[i].GetProperty("index").GetInt32()), sizes[i].GetDouble());

        var body = await ReadArchivedStockAsync(reference);
        var original = JsonSerializer.Serialize(body);
        var accepted = BrepOperations.TryRoundSelectedEdgesWithRefusal(body, rounds, out var result, out var faces, out var refusal);

        await Assert.That(accepted).IsTrue();
        await Assert.That(refusal).IsNull();
        var rounded = result!;
        rounded.ValidateTopology(requireMatchingTrimParameters: true);
        var read = BrepConverter.ToKernel(rounded, validateTopology: true);
        await Assert.That(read.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(read.IsManifoldSolid).IsTrue();
        await Assert.That(faces.Length).IsEqualTo(4);
        await Assert.That(faces.Distinct().Count()).IsEqualTo(4);
        await Assert.That(faces.SequenceEqual(faces.OrderBy(face => face.Index))).IsTrue();
        var labels = faces.Select(face => rounded.Faces[face.Index].SurfaceLabel).ToArray();
        await Assert.That(labels.OfType<CylinderSurfaceRecord>().Count(cylinder => cylinder.Radius == rounds[0].Radius)).IsEqualTo(3);
        var ball = labels.OfType<BallPatchSurfaceRecord>().Single();
        await Assert.That(ball.Radius).IsEqualTo(rounds[0].Radius);
        await Assert.That(new Point3d(ball.Center.X, ball.Center.Y, ball.Center.Z)
            .OffsetFrom(new(rounds[0].Radius, rounds[0].Radius, rounds[0].Radius)).Length).IsLessThan(1e-9);

        var expected = fixture.RootElement.GetProperty("rig").GetProperty("measured");
        await Assert.That((read.Faces.Length, read.Edges.Length, read.Vertices.Length)).IsEqualTo((
            expected.GetProperty("faces").GetInt32(), expected.GetProperty("edges").GetInt32(),
            expected.GetProperty("vertices").GetInt32()));
        var measured = BrepOperations.Measure(rounded, 1e-9);
        await Assert.That(measured.SolidCount).IsEqualTo(expected.GetProperty("body_count").GetInt32());
        await Assert.That(measured.SurfaceArea).IsEqualTo(expected.GetProperty("area_mm2").GetDouble()).Within(1e-5);
        await Assert.That(measured.Volume).IsEqualTo(expected.GetProperty("volume_mm3").GetDouble()).Within(1e-5);
        await Assert.That(JsonSerializer.Serialize(body)).IsEqualTo(original);
    }

    /// <summary>Reports the archived cube's limiting edge only when the common round radius consumes its length.</summary>
    [Test]
    [Arguments(20d, true, false)]
    [Arguments(19.99d, false, false)]
    [Arguments(20d, true, true)]
    public async Task Should_distinguish_the_round_that_takes_the_whole_box_corner_edge(double radius, bool exhausted, bool translated)
    {
        const string refusalHash = "30E8E744D65E0DD08F4D8DCF6B0AA9AF8F4C7FF38D181D3078E90CA54F520AB5";
        var reference = Path.Combine(AppContext.BaseDirectory, "Reference");
        var native = await File.ReadAllBytesAsync(Path.Combine(reference, Stem + "refused.json"));
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(native))).IsEqualTo(refusalHash);
        var body = await ReadArchivedStockAsync(reference);
        if (translated)
            body = BrepConverter.ToRecordWithRadialUses(BrepConverter.ToKernel(body, validateTopology: true).Translate(new(100, 200, 300)));
        var before = JsonSerializer.Serialize(body);
        BrepEdgeRound[] rounds = [new(new(9), radius), new(new(7), radius), new(new(8), radius)];

        var accepted = BrepOperations.TryRoundSelectedEdgesWithRefusal(body, rounds, out var result, out var faces, out var refusal);
        await Assert.That(JsonSerializer.Serialize(body)).IsEqualTo(before);
        if (!exhausted)
        {
            await Assert.That(refusal is BrepSelectedRoundRefusal.CornersTakeWholeEdge).IsFalse();
            return;
        }

        await Assert.That(accepted).IsFalse();
        await Assert.That(result).IsNull();
        await Assert.That(faces).IsEmpty();
        var fit = refusal as BrepSelectedRoundRefusal.CornersTakeWholeEdge ??
            throw new InvalidOperationException("The selected corner consumes the full length of its limiting edge.");
        await Assert.That(fit.Edge).IsEqualTo(new BrepEdgeId(9));
        await Assert.That(fit.EdgeMidpoint).IsEqualTo(translated ? new Coordinate3(110, 200, 300) : new Coordinate3(10, 0, 0));
        await Assert.That(fit.FitRadius).IsEqualTo(19.99d).Within(1e-12);
    }

    private static async Task<BrepRecord> ReadArchivedStockAsync(string reference)
    {
        const string archiveHash = "716CE20EB3F5A68A52228DE3EABF54FF11CAECC1A402A5056BACA5900AD63A72";
        var archive = await File.ReadAllBytesAsync(Path.Combine(reference, Stem + "reduce-fit.bodies.json.gz"));
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(archive))).IsEqualTo(archiveHash);
        using var source = new MemoryStream(archive);
        using var gzip = new GZipStream(source, CompressionMode.Decompress);
        using var bodies = JsonDocument.Parse(gzip);
        return BrepConverter.FromSolidCoreRecord(bodies.RootElement.GetProperty("b2"));
    }
}
