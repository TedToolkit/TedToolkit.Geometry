// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class OffAxisBlindBoreDraftTests
{
    private const double Reach = 1e-7;
    private const double Taper = Math.PI / 60;

    [Test]
    public async Task Should_draft_the_outer_wall_through_the_off_axis_blind_bore()
    {
        var input = await ReadStock();
        var snapshot = JsonSerializer.Serialize(input);
        var original = BrepConverter.ToKernel(input, validateTopology: true);
        var seed = ReadSeed(original);
        await Assert.That(original.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(Region(original, new(-1.42, .02, 3.95), exterior: false)).IsTrue();
        await Assert.That(Region(original, new(0, 1.43, 3.8), exterior: false)).IsTrue();
        var draft = new SurfaceDraftRecord(default, new(0, 0, 1), new(0, 0, 1), Taper);
        var hasSupport = BrepOperations.TryDraftSurface(input, seed.Outside, draft, out var support, out var refusal);
        await Assert.That(hasSupport).IsTrue();
        await Assert.That(refusal).IsEqualTo(DraftSurfaceRefusal.None);
        await Assert.That(support!.Net.Support is ConeSurfaceRecord).IsTrue();

        var portable = BrepOperations.DraftFaces(input, [seed.Outside], draft);
        portable.ValidateTopology(requireMatchingTrimParameters: true);
        var result = BrepConverter.ToKernel(portable, validateTopology: true);
        await Assert.That(result.CheckBrep(BrepValidationLevel.Full).Findings.ToArray()).IsEmpty();
        await Assert.That(result.IsManifoldSolid).IsTrue();
        await Assert.That(result.GetMaterialCensus()).IsEqualTo((1, 0));
        var counts = (result.Faces.Length, result.Edges.Length, result.Vertices.Length);
        await Assert.That(counts is (6, 12, 8) or (5, 9, 6)).IsTrue();
        var area = result.GetSurfaceArea(1e-8);
        var volume = result.GetVolume(1e-8);
        await Assert.That(area).IsEqualTo(47.83660050590532).Within(5e-5);
        await Assert.That(volume).IsEqualTo(24.440643423683024).Within(2.5e-5);
        await Assert.That(volume).IsEqualTo(ExpectedLensVolume()).Within(2.5e-5);
        var cones = FindFaces(result, face => face.SurfaceLabel is ConeFaceLabel);
        var bore = FindFaces(result, face => face.SurfaceLabel is CylinderFaceLabel label &&
            Math.Abs(label.Radius - .15) <= Reach && Math.Abs(label.Frame.Origin.X + 1.25) <= Reach);
        await Assert.That(cones.Count).IsGreaterThan(0);
        await Assert.That(bore.Count).IsGreaterThan(0);
        await Assert.That(cones.All(id => result.GetFace(id).DraftedSurface is { OriginalSupport: CylinderSurface3d })).IsTrue();
        await Assert.That(HasNotchedLoop(result, cones, bore, 4)).IsTrue();
        await Assert.That(HasNotchedLoop(result, cones, bore, 2.8)).IsTrue();
        await Assert.That(Region(result, new(-1.42, .02, 3.95), exterior: true)).IsTrue();
        await Assert.That(Region(result, new(-1.24, .02, 3.95), exterior: true)).IsTrue();
        await Assert.That(Region(result, new(-1.22, .05, 2.75), exterior: false)).IsTrue();
        await Assert.That(Region(result, new(0, 1.43, 3.8), exterior: true)).IsTrue();
        await Assert.That(Region(result, new(0, 1.27, 3.9), exterior: false)).IsTrue();
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(snapshot);
    }

    [Test]
    public async Task Should_refuse_when_the_replacement_does_not_meet_both_blind_bore_levels()
    {
        var input = await ReadStock();
        var snapshot = JsonSerializer.Serialize(input);
        var original = BrepConverter.ToKernel(input, validateTopology: true);
        var seed = ReadSeed(original);

        // With this taper the outer wall first crosses the bore above the floor,
        // so the result does not have the two bounded transverse section ends of this case.
        var draft = new SurfaceDraftRecord(default, new(0, 0, 1), new(0, 0, 1), Math.PI / 100);
        await Assert.That(() => BrepOperations.DraftFaces(input, [seed.Outside], draft)).Throws<NotSupportedException>();
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(snapshot);
    }

    private static (BrepFaceId Outside, BrepFaceId Bore) ReadSeed(Brep body)
    {
        var roof = Enumerable.Range(0, body.Faces.Length).Select(i => new BrepFaceId(i))
            .Single(id => body.GetFace(id) is { Plane: not null, Loops.Length: 2 });
        var top = body.GetFace(roof);
        var a = body.GetLoop(top.Loops[0]).Edges[0].Edge;
        var b = body.GetLoop(top.Loops[1]).Edges[0].Edge;
        return (Other(a), Other(b));

        BrepFaceId Other(BrepEdgeId rim) => body.GetRadialEdgeUses(rim).ToArray().Single(use => use.Face != roof).Face;
    }

    private static HashSet<BrepFaceId> FindFaces(Brep body, Func<BrepFace, bool> matches) =>
        Enumerable.Range(0, body.Faces.Length).Select(i => new BrepFaceId(i)).Where(id => matches(body.GetFace(id))).ToHashSet();

    private static bool HasNotchedLoop(Brep body, HashSet<BrepFaceId> outside, HashSet<BrepFaceId> bore, double station)
    {
        var caps = FindFaces(body, face => face.NurbsForm.ControlPoints.ToArray().All(point => Math.Abs(point.Z - station) <= Reach));
        foreach (var id in caps)
        foreach (var loop in body.GetFace(id).Loops)
        {
            var uses = body.GetLoop(loop).Edges.ToArray();
            var neighbors = uses.SelectMany(use => body.GetRadialEdgeUses(use.Edge).ToArray()).Select(use => use.Face).ToHashSet();
            if (neighbors.Overlaps(outside) && neighbors.Overlaps(bore))
                return true;
        }
        return false;
    }

    private static bool Region(Brep body, Point3d p, bool exterior) =>
        body.ClassifyPoint(p, includeBoundary: false).Region is { } id &&
        body.GetRegion(id).IsExterior == exterior && (exterior || !body.GetRegion(id).IsVoid);

    private static double ExpectedLensVolume()
    {
        const double start = 2.8;
        const double end = 4;
        const double r0 = 1.5;
        const double d = 1.25;
        const double bore = .15;
        const int panels = 1024;
        var slope = Math.Tan(Taper);
        var r1 = r0 - end * slope;
        var frustum = Math.PI * end / 3 * (r0 * r0 + r0 * r1 + r1 * r1);
        var step = (end - start) / panels;
        var overlap = Lens(start) + Lens(end);
        for (var i = 1; i < panels; i++)
            overlap += (i % 2 == 0 ? 2 : 4) * Lens(start + step * i);
        return frustum - step * overlap / 3;

        double Lens(double z)
        {
            var r = r0 - z * slope;
            var product = (-d + r + bore) * (d + r - bore) * (d - r + bore) * (d + r + bore);
            return r * r * Math.Acos((d * d + r * r - bore * bore) / (2 * d * r)) +
                bore * bore * Math.Acos((d * d + bore * bore - r * r) / (2 * d * bore)) - Math.Sqrt(product) / 2;
        }
    }

    private static async Task<BrepRecord> ReadStock()
    {
        var bytes = await File.ReadAllBytesAsync(Path.Combine(AppContext.BaseDirectory, "Reference",
            "18629-draft-cylinder-side-past-a-hole-near-its-rim.bodies.json.gz"));
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(bytes)))
            .IsEqualTo("9386CC44C177861428619198501700BBB93BD7A7B051FBD951E8C613FE358F1C");
        using var memory = new MemoryStream(bytes);
        using var gzip = new GZipStream(memory, CompressionMode.Decompress);
        using var json = await JsonDocument.ParseAsync(gzip);
        var result = BrepConverter.FromSolidCoreRecord(json.RootElement.GetProperty("b9"));
        result.ValidateTopology(requireMatchingTrimParameters: true);
        return result;
    }
}
