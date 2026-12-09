using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class ShellWallsTouchTests
{
    /// <summary>Reports the contact kind for the pinned notched plate's inward shell refusal.</summary>
    [Test]
    public async Task Should_report_tangential_wall_contact_on_the_pinned_plate()
    {
        const string stem = "4711-shell-block-with-hole-clipped-by-notch";
        const string bodiesHash = "6FEC6B93D7D78ECAB7C9D99E9CB3F4C8CBE31DC3C30BE9D2C2FBF4DF3435517E";
        const string caseHash = "38727B9C4FB00C948F1768D63691782781B6803365670BC1F91CB6E0495B6A40";
        var folder = Path.Combine(AppContext.BaseDirectory, "Reference");
        var bodiesBytes = await File.ReadAllBytesAsync(Path.Combine(folder, stem + ".bodies.json.gz"));
        var caseBytes = await File.ReadAllBytesAsync(Path.Combine(folder, stem + ".json"));
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(bodiesBytes))).IsEqualTo(bodiesHash);
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(caseBytes))).IsEqualTo(caseHash);

        using var archive = new MemoryStream(bodiesBytes);
        using var gzip = new GZipStream(archive, CompressionMode.Decompress);
        using var bodies = JsonDocument.Parse(gzip);
        using var fixture = JsonDocument.Parse(caseBytes);
        var calls = fixture.RootElement.GetProperty("calls");
        var parameters = calls[calls.GetArrayLength() - 1].GetProperty("params");
        var thickness = parameters.GetProperty("thickness").GetDouble();
        var opening = new BrepFaceId(parameters.GetProperty("open_faces").GetProperty("picked")[0].GetProperty("index").GetInt32());
        // The final shell operand is a tagged copy of the archived b22 stock.
        var body = BrepConverter.FromSolidCoreRecord(bodies.RootElement.GetProperty("b22"));
        var before = JsonSerializer.Serialize(body);

        var error = (await Assert.That(() => BrepOperations.Shell(body, thickness, [opening]))
            .Throws<BrepOffsetWallsTouchException>())!;
        await Assert.That(error.Contact).IsEqualTo(BrepOffsetWallContact.Touch);
        await Assert.That(JsonSerializer.Serialize(body)).IsEqualTo(before);
    }
}
