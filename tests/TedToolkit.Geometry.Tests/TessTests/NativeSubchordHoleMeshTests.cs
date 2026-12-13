// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.IO.Compression;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class NativeSubchordHoleMeshTests
{
    /// <summary>Preserves the bore of the pinned plate when the chord tolerance exceeds its diameter.</summary>
    [Test]
    public async Task Should_keep_the_native_small_hole_watertight_and_preserve_its_wall_area()
    {
        // SolidCraft display_plan_tests.rs::a_hole_far_below_the_tolerance_keeps_its_area.
        using var file = File.OpenRead(Path.Combine(AppContext.BaseDirectory, "Reference", "plate_990_with_small_hole.json.gz"));
        using var compressed = new GZipStream(file, CompressionMode.Decompress);
        using var document = JsonDocument.Parse(compressed);
        var record = BrepConverter.FromSolidCoreRecord(document.RootElement);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var mesh = BrepTessellator.TessellateAll(record, new BrepTessellationOptions(2));
        await Assert.That(mesh.GetFacesWithTriangles(record.Faces.Length).All(covered => covered)).IsTrue();

        const double radius = .5;
        const double plateWidth = 990;
        const double plateHeight = 10;
        const double center = plateWidth / 2;
        var maximumChord = radius * Math.Sqrt(2) * (1 + 1e-6);
        // A native line can be represented by a spline in Kernel when it has a nonunit edge clock.
        var rims = document.RootElement.GetProperty("edges").EnumerateArray()
            .Select((edge, id) => (Kind: edge.GetProperty("curve").GetProperty("kind").GetString(), Id: id))
            .Where(edge => edge.Kind != "line").ToArray();
        await Assert.That(rims.Length).IsGreaterThanOrEqualTo(2);
        foreach (var rim in rims)
        {
            var points = mesh.EdgeVertices[rim.Id].Select(index => mesh.Vertices[index]).ToArray();
            await Assert.That(points.Length).IsGreaterThanOrEqualTo(2);
            await Assert.That(points.All(point => Math.Abs(double.Hypot(point.X - center, point.Y - center) - radius) < 1e-6)).IsTrue();
            await Assert.That(points.Zip(points.Skip(1), Distance).All(distance => distance <= maximumChord)).IsTrue();
        }

        var sides = mesh.Triangles.SelectMany(t => new[] { (t.A, t.B), (t.B, t.C), (t.C, t.A) })
            .ToLookup(side => side.Item1 < side.Item2 ? side : (side.Item2, side.Item1));
        await Assert.That(sides.All(pair => pair.Key.Item1 != pair.Key.Item2 && pair.Count() == 2 &&
            pair.First() == (pair.Last().Item2, pair.Last().Item1))).IsTrue();
        var outsideArea = 2 * (plateWidth * plateWidth + 2 * plateWidth * plateHeight);
        var wall = mesh.GetSurfaceArea() - outsideArea + 2 * Math.PI * radius * radius;
        await Assert.That(wall).IsGreaterThan(4 * Math.Sqrt(2) * radius * plateHeight * .99);
    }

    private static double Distance(Coordinate3 a, Coordinate3 b) => new Vector3d(a.X - b.X, a.Y - b.Y, a.Z - b.Z).Length;
}
