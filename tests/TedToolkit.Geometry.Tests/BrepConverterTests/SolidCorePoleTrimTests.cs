using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class SolidCorePoleTrimTests
{
    [Test]
    public async Task Should_complete_the_held_pole_loop_after_small_native_trim_roundoff()
    {
        const string archiveName = "4567-shell-spline-revolved-vase.bodies.json.gz";
        var bytes = await File.ReadAllBytesAsync(Path.Combine(AppContext.BaseDirectory, "Reference", archiveName));
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(bytes)))
            .IsEqualTo("CCAA89D5141B725A3E64E5826A97E45D43F313E6ABD35A297BC6B7F5F9702EF5");
        using var compressed = new GZipStream(new MemoryStream(bytes), CompressionMode.Decompress);
        using var archive = await JsonDocument.ParseAsync(compressed);
        var record = BrepConverter.FromSolidCoreRecord(archive.RootElement.GetProperty("b2"));
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        var faceId = new BrepFaceId(3);
        var loopId = body.GetFace(faceId).Loops[0];
        var loop = body.GetLoop(loopId);
        var seam = new BrepEdgeId(7);
        var uses = body.GetRadialEdgeUses(seam).ToArray();
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((7, 12, 7));
        await Assert.That(loop.TrimCount).IsEqualTo(4);
        await Assert.That(uses.Length).IsEqualTo(2);
        await Assert.That(uses.All(use => use.Face == faceId) && uses[0].IsUpper != uses[1].IsUpper).IsTrue();
        await Assert.That(loop.GetTrim(3).SingularVertex).IsEqualTo(body.GetEdge(seam).StartVertex);
        await Assert.That(body.GetFaceLoopOrientation(faceId, loopId)).IsEqualTo(BrepLoopOrientation.Counterclockwise);
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(body.GetVolume(1e-8)).IsEqualTo(46402.293331047054).Within(1e-4);
    }
}
