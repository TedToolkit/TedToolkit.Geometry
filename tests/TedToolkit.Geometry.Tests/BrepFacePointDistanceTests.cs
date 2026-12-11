// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays query.api_queries box face point solves and the named query failures.

using System.Security.Cryptography;
using System.Text.Json;

namespace TedToolkit.Geometry.Tests;

internal sealed class BrepFacePointDistanceTests
{
    [Test]
    public async Task Should_replay_both_native_face_solvers_for_the_box_point_matrix()
    {
        var inputPath = Path.Combine(AppContext.BaseDirectory, "Reference", "solidcore-query-face-centres-input.json");
        var goldenPath = Path.Combine(AppContext.BaseDirectory, "Reference", "solidcore-query-api-goldens.jsonl");
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(File.ReadAllBytes(inputPath))))
            .IsEqualTo("D3FEFDA9B7208211FF58F9F42A40E615BA3E2311CB9CBFC195057826B02E46B8");
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(File.ReadAllBytes(goldenPath))))
            .IsEqualTo("E61DC2884FD15B1D180B35E5C19CDBEE2A7988654E4E79E4A5CF185A1B691C12");
        using var inputs = JsonDocument.Parse(File.ReadAllBytes(inputPath));
        var cases = inputs.RootElement.GetProperty("cases").EnumerateArray().ToDictionary(
            c => c.GetProperty("name").GetString()!,
            c =>
            {
                var data = c.GetProperty("inputs").GetProperty("data");
                var index = data[20].GetDouble();
                if (!double.IsInteger(index) || index is < 0 or > 5)
                    throw new InvalidDataException($"Invalid native face index {index}.");
                return (Face: (int)index, Point: new Point3d(data[11].GetDouble(), data[12].GetDouble(), data[13].GetDouble()));
            });
        var box = BrepPrimitives.CreateBox(default, 10, 10, 10);
        // Native order on this primitive is y+, y-, x-, z-, x+, z+.
        BrepFaceId[] faces = [new(5), new(4), new(2), new(0), new(3), new(1)];
        var points = cases.Values.Select(x => x.Point).Distinct().ToArray();
        await Assert.That(points.Length).IsEqualTo(9);
        await Assert.That(box.TryGetFacePointDistances(faces, points, 1000, out var distances, out var failure)).IsTrue();
        await Assert.That(failure).IsNull();
        var seen = new HashSet<string>(StringComparer.Ordinal);
        foreach (var line in File.ReadLines(goldenPath))
        {
            using var output = JsonDocument.Parse(line);
            var row = output.RootElement;
            if (!row.TryGetProperty("case", out var name) || !cases.TryGetValue(name.GetString()!, out var query))
                continue;
            await Assert.That(seen.Add(name.GetString()!)).IsTrue();
            var column = Array.IndexOf(points, query.Point);
            var expected = row.GetProperty("values").GetProperty("geometry")[3].GetDouble();
            var measured = distances[query.Face][column];
            await Assert.That(measured.HasValue).IsTrue().Because(name.GetString()!);
            await Assert.That(Math.Abs(measured.GetValueOrDefault() - expected)).IsLessThan(1e-9).Because(name.GetString()!);
        }
        await Assert.That(seen.Count).IsEqualTo(108);
    }

    [Test]
    public async Task Should_cull_by_the_face_box_and_retain_independent_rows_and_probes()
    {
        var box = BrepPrimitives.CreateBox(default, 10, 10, 10);
        BrepFaceId[] faces = [new(0), new(1), new(0)];
        Point3d[] points = [new(-1, -1, 0), new(2, 2, 10), new(-2, 0, 0), new(2, 2, 10)];
        await Assert.That(box.TryGetFacePointDistances(faces, points, 1, out var matrix, out var failure)).IsTrue();
        await Assert.That(failure).IsNull();
        await Assert.That(matrix.Length).IsEqualTo(3);
        await Assert.That(matrix[0][0].HasValue).IsTrue();
        await Assert.That(Math.Abs(matrix[0][0].GetValueOrDefault() - Math.Sqrt(2))).IsLessThan(1e-12);
        await Assert.That(matrix[0][1]).IsNull();
        await Assert.That(matrix[0][2]).IsNull();
        await Assert.That(matrix[1][0]).IsNull();
        await Assert.That(matrix[1][1].HasValue).IsTrue();
        await Assert.That(Math.Abs(matrix[1][1].GetValueOrDefault())).IsLessThan(1e-12);
        await Assert.That(matrix[1][3].HasValue).IsTrue();
        await Assert.That(Math.Abs(matrix[1][3].GetValueOrDefault())).IsLessThan(1e-12);
        await Assert.That(matrix[2].SequenceEqual(matrix[0])).IsTrue();

        foreach (var reach in new[] { -1d, double.NaN, double.PositiveInfinity })
        {
            await Assert.That(box.TryGetFacePointDistances(faces, [], reach, out var refused, out failure)).IsFalse();
            await Assert.That(refused.Length).IsEqualTo(0);
            await Assert.That(failure).IsEqualTo(BrepPointQueryFailure.InvalidReach);
        }
        await Assert.That(box.TryGetFacePointDistances(faces, [], 0, out var emptyColumns, out failure)).IsTrue();
        await Assert.That(emptyColumns.Length).IsEqualTo(3);
        await Assert.That(emptyColumns.All(c => c.Length == 0)).IsTrue();
        await Assert.That(failure).IsNull();
        Point3d[] mixed = [new(double.NaN, 1e6, 0), new(1, 1, 0), new(double.PositiveInfinity, 0, 0)];
        await Assert.That(box.TryGetFacePointDistances([], mixed, 0, out var noFaces, out failure)).IsTrue();
        await Assert.That(noFaces.Length).IsEqualTo(0);
        await Assert.That(box.TryGetFacePointDistances([new(0)], mixed, 0, out var mixedRow, out failure)).IsTrue();
        await Assert.That(mixedRow[0][0]).IsNull();
        await Assert.That(mixedRow[0][1].HasValue).IsTrue();
        await Assert.That(Math.Abs(mixedRow[0][1].GetValueOrDefault())).IsLessThan(1e-12);
        await Assert.That(mixedRow[0][2]).IsNull();
        await Assert.That(failure).IsNull();
        double?[][] partial = [[10d]];
        await Assert.That(() => box.TryGetFacePointDistances([new(0), new(99)], points, 1, out partial, out _))
            .Throws<ArgumentOutOfRangeException>();
        await Assert.That(partial.Length).IsEqualTo(0);
        using var cancelled = new CancellationTokenSource();
        cancelled.Cancel();
        await Assert.That(() => box.TryGetFacePointDistances(faces, points, 1, out _, out _, cancelled.Token))
            .Throws<OperationCanceledException>();
    }

    [Test]
    public async Task Should_return_the_named_edge_or_face_absence_from_point_picks()
    {
        var box = BrepPrimitives.CreateBox(default, 10, 10, 10);
        await Assert.That(box.TryFindEdge(new(5, 0, 0), out var edge, out var failure)).IsTrue();
        await Assert.That(edge.Distance).IsEqualTo(0d);
        await Assert.That(edge.Edge.HasValue && edge.EdgeParameter.HasValue).IsTrue();
        await Assert.That(failure).IsNull();
        await Assert.That(box.TryFindFace(new(3, 4, 10), out var face, out failure)).IsTrue();
        await Assert.That(face).IsEqualTo(new BrepFaceId(1));
        await Assert.That(failure).IsNull();

        var empty = Brep.Boolean(box, box, BrepBooleanOperation.Difference);
        await Assert.That(empty.TryFindEdge(default, out _, out failure)).IsFalse();
        await Assert.That(failure).IsEqualTo(BrepPointQueryFailure.NoEdgeAtPoint);
        await Assert.That(empty.TryFindFace(default, out _, out failure)).IsFalse();
        await Assert.That(failure).IsEqualTo(BrepPointQueryFailure.NoFaceAtPoint);
    }
}
