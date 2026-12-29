using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

// Inputs from solidcore-tess/src/ray.rs and the current-pin native scene capture.
internal static class TessRaySceneFixture
{
    private const string BoxHash = "708CD2881A7B41CCDC63C30E62A7048BECF88F210BA45284D5A3F14A36F0935E";
    private const string PlacedBoxHash = "B3C9B4E51F87E3D6FBC86F409F9D9E1F3C0AC463D586623AE7795FFFDA52BABD";
    private const string FaceCapBoxHash = "152F06CAC7CA6F336246246D8FB4C6E834CE3B1F1EFEBD9E04A4E80204785426";

    internal readonly record struct RawRay(Point3d Origin, Vector3d Direction, double Lower, double Upper);
    internal sealed record SceneInput(BrepRecord Edited, int?[] Owners, BrepRecord[] Context);
    internal sealed record RayCase(string Name, SceneInput Scene, RawRay Ray);
    internal sealed record PrepareCase(string Name, SceneInput Scene, string Error);

    private static readonly RawRay Local = new(new(-2, 1, 2), new(2, 0, 0), 0, 4);
    private static readonly RawRay Both = new(new(-14, 5.141172093548649, -6.4960109054255135),
        new(15, -3.641172093548649, 8.496010905425514), 0, 4);
    private static readonly string ReferenceDirectory = Path.Combine(AppContext.BaseDirectory, "Reference");
    private static readonly Lazy<BrepRecord> Box = new(() => ReadRecord("box_2x3x4", BoxHash));
    private static readonly Lazy<BrepRecord> Placed = new(() => ReadRecord("box_2x3x4_placed", PlacedBoxHash));
    private static readonly Lazy<BrepRecord> FaceCapBox = new(() => ReadRecord("rig_tapered_text_cut_over_block_edge", FaceCapBoxHash));

    internal static RayCase[] NativeRayCases()
    {
        var box = Box.Value;
        var placed = Placed.Value;
        var owners = NativeFaceOwners(box);
        var placedOwners = NativeFaceOwners(placed);
        var local = new SceneInput(box, owners, []);
        return
        [
            new("interior", local, Local),
            new("finite-clip-miss", local, Local with { Upper = .75 }),
            new("finite-clip-exit", local, Local with { Lower = 1.2, Upper = 3 }),
            new("foreign", new(box, new int?[box.Faces.Length], []), Local),
            new("context-tie", new(box, owners, [box]), Local),
            new("context-before", new(placed, placedOwners, [box]), Both),
            new("context-behind", new(box, owners, [placed]), Both),
        ];
    }

    internal static RayCase[] InvalidRays()
    {
        var box = Box.Value;
        var scene = new SceneInput(box, NativeFaceOwners(box), []);
        return
        [
            new("reversed-depth", scene, Local with { Lower = 4, Upper = 0 }),
            new("equal-depth", scene, Local with { Lower = 4, Upper = 4 }),
            new("negative-lower", scene, Local with { Lower = -.25 }),
            new("zero-direction", scene, Local with { Direction = new(-0.0, +0.0, -0.0) }),
            new("nonfinite-origin", scene, Local with { Origin = new(double.NaN, 1, 2) }),
            new("nonfinite-direction", scene, Local with { Direction = new(2, double.PositiveInfinity, 0) }),
            new("nonfinite-upper", scene, Local with { Upper = double.PositiveInfinity }),
            new("nonfinite-lower", scene, Local with { Lower = double.NaN }),
        ];
    }

    internal static RayCase[] EmptyRays()
    {
        var empty = new BrepRecord(BrepRecord.CurrentVersion, [], [], [], [], [], []);
        var scene = new SceneInput(empty, [], []);
        return
        [
            new("empty", scene, Local),
            new("empty-nonzero-subnormal-direction", scene, Local with { Direction = new(double.Epsilon, -0.0, +0.0) }),
            new("empty-signed-zero-lower", scene, Local with { Lower = -0.0 }),
        ];
    }

    internal static PrepareCase[] InvalidPreparationCases()
    {
        var box = Box.Value;
        var owners = NativeFaceOwners(box);
        var tooManyContexts = Enumerable.Repeat(box, 65).ToArray();
        // The pinned 459-face record crosses 8,192 faces in 18 contexts, below the context cap.
        var tooManyFaces = Enumerable.Repeat(FaceCapBox.Value, 18).ToArray();
        return
        [
            new("owner-count", new(box, owners[..^1], []), "InvalidOwnerMap"),
            new("owner-count-before-context-cap", new(box, owners[..^1], tooManyContexts), "InvalidOwnerMap"),
            new("context-cap", new(box, owners, tooManyContexts), "GeometryBudget"),
            new("face-cap", new(box, owners, tooManyFaces), "GeometryBudget"),
        ];
    }

    internal static BrepRecord ReadNativeCylinder() =>
        ReadRecord("cylinder_r10_h5", "0660AFA72B6E9CC14DE08F91CE0BE82D49EDF7362BA0C411B5EC5BC0C76A059D");

    private static int?[] NativeFaceOwners(BrepRecord record) =>
        Enumerable.Range(0, record.Faces.Length).Select(index => (int?)index).ToArray();

    private static BrepRecord ReadRecord(string name, string expectedSha)
    {
        using var file = File.OpenRead(Path.Combine(ReferenceDirectory, $"{name}.json.gz"));
        var hash = System.Convert.ToHexString(SHA256.HashData(file));
        if (!hash.Equals(expectedSha, StringComparison.Ordinal))
            throw new InvalidDataException($"The pinned scene fixture '{name}' has SHA-256 '{hash}', expected '{expectedSha}'.");

        file.Position = 0;
        using var gzip = new GZipStream(file, CompressionMode.Decompress);
        using var document = JsonDocument.Parse(gzip);
        return BrepConverter.FromSolidCoreRecord(document.RootElement);
    }
}
