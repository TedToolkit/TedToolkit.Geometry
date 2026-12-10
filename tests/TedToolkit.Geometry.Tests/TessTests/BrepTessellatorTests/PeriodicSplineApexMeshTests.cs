// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors

using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests.BrepTessellatorTests;

internal sealed class PeriodicSplineApexMeshTests
{
    /// <summary>Tessellates the #4567 stock pole without changing the ring shared with its neighboring wall.</summary>
    [Test]
    public async Task Should_mesh_the_recorded_rotational_pole_with_ordinary_options()
    {
        var stock = await ReadStock();
        await CheckMesh(stock, 46402.293331047054);
    }

    /// <summary>Tessellates both poles and the opening of the #4567 inward shell using the default face layout.</summary>
    [Test]
    public async Task Should_mesh_the_shell_with_outward_facets_and_the_original_rim_ownership()
    {
        var stock = await ReadStock();
        var shell = BrepOperations.Shell(stock, -2, [new(6)]);
        await CheckMesh(shell, 11609.122935440337);
    }

    private static async Task CheckMesh(BrepRecord record, double expected)
    {
        var mesh = BrepTessellator.TessellateAll(record, new BrepTessellationOptions(.1, maximumEdgeLength: 2)
        {
            IncludeCornerNormals = true,
        });
        await Assert.That(mesh.Triangles.Select(triangle => triangle.Face).Distinct().Count()).IsEqualTo(record.Faces.Length);
        await Assert.That(mesh.EdgeFaces[6].Order().ToArray()).IsEquivalentTo(new[] { 2, 3 });
        await Assert.That(mesh.EdgeFaces[7]).IsEquivalentTo(new[] { 3 });
        var loop = mesh.EdgeVertices[6];
        await Assert.That(loop.Length).IsGreaterThan(3);
        await Assert.That(loop[0]).IsEqualTo(loop[^1]);
        var shells = new Dictionary<(int First, int Last), (int Count, int Direction)>();
        var facesPointOutward = true;
        for (var i = 0; i < mesh.Triangles.Length; i++)
        {
            var face = mesh.Triangles[i];
            Track(face.A, face.B);
            Track(face.B, face.C);
            Track(face.C, face.A);
            var corners = mesh.CornerNormals[i];
            var a = Point(face.A);
            var facet = Point(face.B).OffsetFrom(a).Cross(Point(face.C).OffsetFrom(a));
            facesPointOutward &= corners.A is { } first && corners.B is { } second && corners.C is { } third &&
                facet.Dot(first.Add(second).Add(third)) > 0;
        }
        await Assert.That(facesPointOutward).IsTrue();
        await Assert.That(shells.Values.All(side => side == (2, 0))).IsTrue();
        await Assert.That(mesh.Vertices.Length - shells.Count + mesh.Triangles.Length).IsEqualTo(2);
        await Assert.That(mesh.GetSignedVolume()).IsEqualTo(expected).Within(expected * .03);

        void Track(int a, int b)
        {
            var side = (Math.Min(a, b), Math.Max(a, b));
            var seen = shells.GetValueOrDefault(side);
            shells[side] = (seen.Count + 1, seen.Direction + (a < b ? 1 : -1));
        }

        Point3d Point(int i)
        {
            var p = mesh.Vertices[i];
            return new(p.X, p.Y, p.Z);
        }
    }

    private static async Task<BrepRecord> ReadStock()
    {
        var path = Path.Combine(AppContext.BaseDirectory, "Reference", "4567-shell-spline-revolved-vase.bodies.json.gz");
        var bytes = await File.ReadAllBytesAsync(path);
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(bytes)))
            .IsEqualTo("CCAA89D5141B725A3E64E5826A97E45D43F313E6ABD35A297BC6B7F5F9702EF5");
        using var compressed = new GZipStream(new MemoryStream(bytes), CompressionMode.Decompress);
        using var archive = await JsonDocument.ParseAsync(compressed);
        return BrepConverter.FromSolidCoreRecord(archive.RootElement.GetProperty("b2"));
    }
}
