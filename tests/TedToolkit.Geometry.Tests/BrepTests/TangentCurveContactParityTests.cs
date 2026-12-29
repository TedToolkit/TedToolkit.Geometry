using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class TangentCurveContactParityTests
{
    [Test]
    public async Task Should_cut_the_fixed_tangent_round_without_an_extra_boundary_station()
    {
        var path = Path.Combine(AppContext.BaseDirectory, "Reference", "solidcore-kern-03-tangent-radius-3_75.json.gz");
        using var file = File.OpenRead(path);
        using var unpacked = new GZipStream(file, CompressionMode.Decompress);
        using var bytes = new MemoryStream();
        unpacked.CopyTo(bytes);
        var captureHash = System.Convert.ToHexString(SHA256.HashData(bytes.GetBuffer().AsSpan(0, (int)bytes.Length)));
        await Assert.That(captureHash).IsEqualTo("3B53156FBB3E206B4587106B4B91EA84AAF5EF3BB596DA210FA8B75F11330CC7");
        bytes.Position = 0;
        using var capture = JsonDocument.Parse(bytes);
        var stock = BrepConverter.FromSolidCoreRecord(capture.RootElement.GetProperty("stock"));
        var cutter = BrepConverter.FromSolidCoreRecord(capture.RootElement.GetProperty("cutter"));

        var cut = BrepOperations.Boolean(stock, cutter, BrepBooleanOperation.Difference);
        cut.ValidateTopology(requireMatchingTrimParameters: true);
        var solid = BrepConverter.ToKernel(cut, validateTopology: true);
        await Assert.That(solid.IsManifoldSolid).IsTrue();
        await Assert.That(solid.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(solid.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That((cut.Faces.Length, cut.Edges.Length, cut.Vertices.Length)).IsEqualTo((6, 12, 8));
        var removed = BrepOperations.Measure(stock, 1e-8).Volume - BrepOperations.Measure(cut, 1e-8).Volume;
        await Assert.That(removed).IsEqualTo(65.56534406682476).Within(1e-5);
    }
}
