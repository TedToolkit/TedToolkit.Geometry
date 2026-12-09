using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class SweptBossRootRoundTests
{
    /// <summary>Installs the four straight rounds and four swept turns of the pinned boss in one solid.</summary>
    [Test]
    public async Task Should_round_the_complete_rectangular_boss_root_with_swept_turns()
    {
        const string stem = "cov-fillet-turn-swept-boss-base-r1";
        const string nativeHash = "D5CC5176E0EF4A0AA76EDE43DB5A28CC41E1074023AD9E47A4F1B1EFE97C8895";
        const string archiveHash = "C7B73CC5BBBF7A2979397A61D9F2246B013D5C1632642CAB1C79781FF5D68013";
        var reference = Path.Combine(AppContext.BaseDirectory, "Reference");
        var native = await File.ReadAllBytesAsync(Path.Combine(reference, stem + ".json"));
        var archive = await File.ReadAllBytesAsync(Path.Combine(reference, stem + ".bodies.json.gz"));
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(native))).IsEqualTo(nativeHash);
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(archive))).IsEqualTo(archiveHash);
        using var fixture = JsonDocument.Parse(native);
        using var gzip = new GZipStream(new MemoryStream(archive), CompressionMode.Decompress);
        using var bodies = JsonDocument.Parse(gzip);
        var stock = BrepConverter.FromSolidCoreRecord(bodies.RootElement.GetProperty("b12"));
        var before = JsonSerializer.Serialize(stock);
        var calls = fixture.RootElement.GetProperty("calls");
        var parameters = calls[calls.GetArrayLength() - 1].GetProperty("params");
        var picked = parameters.GetProperty("edges").GetProperty("picked");
        var sizes = parameters.GetProperty("sizes");
        var rounds = new BrepEdgeRound[picked.GetArrayLength()];
        for (var i = 0; i < rounds.Length; i++)
            rounds[i] = new(new(picked[i].GetProperty("index").GetInt32()), sizes[i].GetDouble());

        var success = BrepOperations.TryRoundSelectedEdgesWithRefusal(stock, rounds, out var rounded, out var made, out var refusal);

        await Assert.That(success).IsTrue();
        await Assert.That(refusal).IsNull();
        var body = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(rounded!))!;
        body.ValidateTopology(requireMatchingTrimParameters: true);
        var result = BrepConverter.ToKernel(body, validateTopology: true);
        await Assert.That(result.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(result.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(made.Length).IsEqualTo(8);
        await Assert.That(made.Distinct().Count()).IsEqualTo(8);
        await Assert.That(made.Count(id => body.Faces[id.Index].SurfaceLabel is CylinderSurfaceRecord { Radius: 1 })).IsEqualTo(4);
        var corners = made.Where(id => body.Faces[id.Index].SurfaceLabel is TorusSurfaceRecord { MajorRadius: 1, MinorRadius: 1 }).ToArray();
        await Assert.That(corners.Length).IsEqualTo(4);
        foreach (var id in corners)
        {
            var face = result.GetFace(id);
            var loop = result.GetLoop(face.Loops[0]);
            await Assert.That(loop.Edges.Length).IsEqualTo(3);
            await Assert.That(loop.TrimCount).IsEqualTo(4);
        }
        await AssertSweptSeamsAsync(result, made);

        var nativeMeasures = fixture.RootElement.GetProperty("rig").GetProperty("measured");
        await Assert.That((result.Faces.Length, result.Edges.Length, result.Vertices.Length)).IsEqualTo((
            nativeMeasures.GetProperty("faces").GetInt32(), nativeMeasures.GetProperty("edges").GetInt32(),
            nativeMeasures.GetProperty("vertices").GetInt32()));
        var measured = BrepOperations.Measure(body, 1e-9);
        await Assert.That(measured.SolidCount).IsEqualTo(nativeMeasures.GetProperty("body_count").GetInt32());
        await Assert.That(measured.SurfaceArea).IsEqualTo(nativeMeasures.GetProperty("area_mm2").GetDouble()).Within(1e-5);
        await Assert.That(measured.Volume).IsEqualTo(nativeMeasures.GetProperty("volume_mm3").GetDouble()).Within(1e-5);
        var pi = Math.PI;
        var analyticArea = 3920 + 17 * pi + pi * pi;
        var analyticVolume = 12500 + 40 * (1 - pi / 4) + pi * (5d / 3 - pi / 2);
        await Assert.That(measured.SurfaceArea).IsEqualTo(analyticArea).Within(1e-5);
        await Assert.That(measured.Volume).IsEqualTo(analyticVolume).Within(1e-5);
        await Assert.That(JsonSerializer.Serialize(stock)).IsEqualTo(before);
    }

    private static async Task AssertSweptSeamsAsync(Brep body, IEnumerable<BrepFaceId> newFaces)
    {
        var exterior = body.Shells.ToArray().Single(shell => body.GetRegion(shell.Region).IsExterior);
        var sides = exterior.Faces.ToArray().ToDictionary(use => use.Face);
        var seams = newFaces.SelectMany(id => body.GetFaceEdgeIds(id)).Distinct().ToArray();

        // Eight band-to-turn ribs, eight band-to-plane rails, and four turn-to-plate arcs.
        await Assert.That(seams.Length).IsEqualTo(20);
        double[] stations = [.25, .5, .75];
        foreach (var id in seams)
        {
            if (body.GetRadialEdgeUses(id).ToArray() is not [var first, var second] || first.Face == second.Face)
                throw new InvalidOperationException($"Swept boss seam {id.Index} does not connect two distinct faces.");
            var edge = body.GetEdge(id);
            foreach (var station in stations)
            {
                var parameter = edge.Interval.Evaluate(station);
                if (!body.TryGetEdgeUseFaceFrame(first, parameter, sides[first.Face], out var a) ||
                    !body.TryGetEdgeUseFaceFrame(second, parameter, sides[second.Face], out var b))
                    throw new InvalidOperationException($"Swept boss seam {id.Index} has no regular frame at {station}.");
                await Assert.That(a.Normal.Direction.Dot(b.Normal.Direction)).IsEqualTo(1).Within(1e-9)
                    .Because($"The two outward normals must agree on swept boss seam {id.Index} at {station}.");
            }
        }
    }
}
