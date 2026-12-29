// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the fixed operands and raw counts of SolidCore gallery cases #3194.

using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class TubeRimBooleanParityTests
{
    private const string OnAxis = "with-a-side-on-the-axis-across-a-sketched-tube-rim";

    /// <summary>Trims the shared rim and keeps one manifold solid with the native face and edge counts.</summary>
    [Test]
    [Arguments("across-a-tube-bore-and-rim", "113C512D491E4623E7788B683BFA6F905456C978E6DBA851AC9D01F600FF0830", 17139.324208707487, 14, 36, 24)]
    [Arguments("across-a-counterbored-tube-rim", "A784ABC8CE09775E96825844B2B6701C24A3D566CF1F52BD4CA554CC28520DCF", 17076.23338676334, 10, 21, 14)]
    [Arguments(OnAxis, "43DB2B2266459F883D2FE2F94F5384C1DF668556F94CC62762F006C445A54683", 17078.6516622011, 10, 20, 13)]
    public async Task Should_join_the_tab_without_internal_rim_seams(string fixture, string hash, double volume,
        int faces, int edges, int vertices)
    {
        using var stream = File.OpenRead(Path.Combine(AppContext.BaseDirectory, "Reference", $"3194-extrude-join-tab-{fixture}.bodies.json.gz"));
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(stream))).IsEqualTo(hash);
        stream.Position = 0;
        using var archive = new GZipStream(stream, CompressionMode.Decompress);
        using var native = JsonDocument.Parse(archive);
        var tube = BrepConverter.FromSolidCoreRecord(native.RootElement.GetProperty("b14"));
        var tab = BrepConverter.FromSolidCoreRecord(native.RootElement.GetProperty("b17"));
        var result = BrepOperations.Boolean(tube, tab, BrepBooleanOperation.Union);
        var reopened = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(result))!;
        reopened.ValidateTopology(requireMatchingTrimParameters: true);
        var solid = BrepConverter.ToKernel(reopened, validateTopology: true);

        await Assert.That(solid.IsManifoldSolid).IsTrue();
        await Assert.That(solid.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That(solid.CheckTopology()).IsEmpty();
        await Assert.That((solid.Faces.Length, solid.Edges.Length, solid.Vertices.Length)).IsEqualTo((faces, edges, vertices));
        await Assert.That(solid.GetVolume(1e-7)).IsEqualTo(volume).Within(.001);

        if (fixture != OnAxis)
            return;

        // The compacted cap still meets both curved walls and keeps its original bore circle.
        var top = Enumerable.Range(0, solid.Faces.Length).Select(i => new BrepFaceId(i)).Single(id =>
            solid.GetFace(id).Plane is { } plane && Math.Abs(plane.Origin.Z - 40) < 1e-8 && Math.Abs(plane.Normal.Z) > 1 - 1e-8);
        var cap = solid.GetFace(top);
        await Assert.That(cap.Loops.Length).IsEqualTo(2);
        var circularRims = solid.GetFaceEdgeIds(top).ToArray().Where(edge => solid.GetEdge(edge).CurveLabel is Circle3d).ToArray();
        await Assert.That(circularRims.Length).IsEqualTo(2);
        foreach (var rim in circularRims)
        {
            var circle = (Circle3d)solid.GetEdge(rim).CurveLabel!;
            var wall = solid.GetRadialEdgeUses(rim).ToArray().Single(use => use.Face != top).Face;
            await Assert.That(solid.GetFace(wall).SurfaceLabel is CylinderFaceLabel cylinder &&
                Math.Abs(circle.Radius - cylinder.Radius) < 1e-8).IsTrue();
        }
        await Assert.That(circularRims.Count(rim => Math.Abs(((Circle3d)solid.GetEdge(rim).CurveLabel!).Radius - 18) < 1e-8 &&
            solid.GetEdge(rim).StartVertex == solid.GetEdge(rim).EndVertex)).IsEqualTo(1);
    }
}
