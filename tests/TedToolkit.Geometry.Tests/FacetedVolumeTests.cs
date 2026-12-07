using System.Collections.Immutable;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class FacetedVolumeTests
{
    private const string Fixture = "faceted_volume";
    private const string Override = "TEDTOOLKIT_FACETED_VOLUME_REFERENCE";

    [Test]
    [Arguments("box")]
    [Arguments("translated")]
    [Arguments("cavity")]
    [Arguments("concave")]
    public async Task Should_match_the_signed_polygonal_volume_of_a_closed_record(string key)
    {
        var native = await Read(key);
        var record = BrepConverter.FromSolidCoreRecord(native.GetProperty("geometry"));
        var restored = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(record))!;
        await Assert.That(BrepOperations.TryGetFacetedVolume(restored, out var volume)).IsTrue().Because(key);
        await Assert.That(volume).IsEqualTo(native.GetProperty("volume").GetDouble()).Within(1e-9);
    }

    [Test]
    [Arguments("reversed")]
    [Arguments("inconsistent")]
    [Arguments("open")]
    [Arguments("duplicated-face")]
    [Arguments("unpaired-edge")]
    [Arguments("curved-edge")]
    [Arguments("wire-shell")]
    public async Task Should_match_native_eligibility_for_shell_and_edge_variations(string key)
    {
        var native = await Read(key);
        var box = BrepConverter.FromSolidCoreRecord((await Read("box")).GetProperty("geometry"));
        var shell = box.Shells[0];
        var edge = box.Edges[0];
        var modified = key switch
        {
            "reversed" => box with { Shells = [shell with { Faces = [.. shell.Faces.Select(Flip)] }] },
            "inconsistent" => box with { Shells = [shell with { Faces = shell.Faces.SetItem(0, Flip(shell.Faces[0])) }] },
            "open" => box with { Shells = [shell with { Faces = shell.Faces.RemoveAt(shell.Faces.Length - 1) }] },
            "duplicated-face" => box with { Shells = [shell with { Faces = shell.Faces.Add(shell.Faces[0]) }] },
            "unpaired-edge" => box with { Edges = box.Edges.SetItem(0, edge with { Uses = edge.Uses!.Value.RemoveAt(1) }) },
            "curved-edge" => box with { Edges = box.Edges.SetItem(0, edge with { Curve = new PolylineRecord([new(0, 0, 0), new(1, 0, 0)]), CurveLabel = null }) },
            _ => box with { Shells = box.Shells.Add(new ShellRecord([], [0])) },
        };
        var expected = native.GetProperty("volume");
        var measured = BrepOperations.TryGetFacetedVolume(modified, out var volume);
        await Assert.That(measured).IsEqualTo(expected.ValueKind != JsonValueKind.Null).Because(key);
        if (measured)
            await Assert.That(volume).IsEqualTo(expected.GetDouble()).Within(1e-9);
    }

    [Test]
    public async Task Should_recover_radial_pairing_from_the_loops_of_an_older_record()
    {
        var native = await Read("box");
        var record = BrepConverter.FromSolidCoreRecord(native.GetProperty("geometry"));
        var oldRecord = record with { Edges = record.Edges.Select(edge => edge with { Uses = null }).ToImmutableArray() };
        await Assert.That(BrepOperations.TryGetFacetedVolume(oldRecord, out var volume)).IsTrue();
        await Assert.That(volume).IsEqualTo(native.GetProperty("volume").GetDouble()).Within(1e-9);
    }

    private static FaceUseRecord Flip(FaceUseRecord use) => use with { IsReversed = !use.IsReversed };
    private static async Task<JsonElement> Read(string key) => (await SolidCoreReference.ReadRecord(Fixture, Override, key)).Record;
}
