using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests.BrepTessellatorTests;

internal sealed class NativeTorusSagCapTests
{
    private const double Chord = .0002;
    private const int MinorSeam = 257;
    private const int MajorSeam = 513;
    private const int InitialInterior = (MinorSeam - 2) * (MajorSeam - 2);

    /// <summary>Retains the paired torus seams and reports measured sag after a bounded face refinement.</summary>
    [Test]
    [Arguments(0, false)]
    [Arguments(16, false)]
    [Arguments(20_000, true)]
    public async Task Should_report_remaining_sag_on_the_closed_native_torus_after_the_point_budget_binds(int added, bool useDefault)
    {
        var record = await ReadTorus();
        var options = useDefault ? new BrepTessellationOptions(Chord) :
            new BrepTessellationOptions(Chord) { MaximumInteriorPointsPerFace = InitialInterior + added };
        var mesh = BrepTessellator.TessellateAll(record, options);

        await Assert.That(mesh.GetFacesWithTriangles(1).Single()).IsTrue();
        await Assert.That(mesh.EdgeVertices[0].Length).IsEqualTo(MinorSeam);
        await Assert.That(mesh.EdgeVertices[1].Length).IsEqualTo(MajorSeam);
        await Assert.That(mesh.EdgeVertices.All(edge => edge[0] == edge[^1])).IsTrue();
        await Assert.That(mesh.Vertices.Length).IsEqualTo(InitialInterior + MinorSeam + MajorSeam - 3 + added);
        await Assert.That(mesh.IsManifoldSolid()).IsTrue();
        await Assert.That(mesh.GetSignedVolume()).IsEqualTo(27 * Math.PI * Math.PI).Within(.04);

        var residual = mesh.FaceRefinementLimits.Single();
        await Assert.That(residual.Face).IsEqualTo(0);
        await Assert.That((residual.Reason & FaceRefinementLimitReason.PointBudget) != 0).IsTrue();
        await Assert.That(residual.ChordTolerance).IsEqualTo(Chord);
        await Assert.That(residual.IsWithinChordTolerance).IsFalse();
        await Assert.That(residual.MaximumChordError).IsGreaterThan(Chord);
        await Assert.That(residual.MaximumChordError).IsLessThan(10 * Chord);
    }

    /// <summary>Refuses a mesh of the native whole torus when its certified seed exceeds the interior budget.</summary>
    [Test]
    [Arguments(0)]
    [Arguments(InitialInterior - 1)]
    public async Task Should_refuse_an_interior_budget_below_the_native_torus_seed(int budget)
    {
        var record = await ReadTorus();
        var options = new BrepTessellationOptions(Chord) { MaximumInteriorPointsPerFace = budget };
        const string reason = "*the whole toroidal chart needs interior samples within the face budget*";
        await Assert.That(() => BrepTessellator.TessellateAll(record, options))
            .Throws<NotSupportedException>().WithMessageMatching(reason);
        await Assert.That(() => BrepTessellator.TessellateAvailable(record, options))
            .Throws<NotSupportedException>().WithMessageMatching(reason);
    }

    private static async Task<BrepRecord> ReadTorus()
    {
        const string fixture = "torus_6_1_5.json.gz";
        var bytes = await File.ReadAllBytesAsync(Path.Combine(AppContext.BaseDirectory, "Reference", fixture));
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(bytes)))
            .IsEqualTo("71A4599028B30871A4C92FDB9206E227B9AB52FD3B65FD52A1AD40E7D409C3C7");
        using var gzip = new GZipStream(new MemoryStream(bytes), CompressionMode.Decompress);
        using var archive = JsonDocument.Parse(gzip);
        return BrepConverter.FromSolidCoreRecord(archive.RootElement);
    }
}
