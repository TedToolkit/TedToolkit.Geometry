// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.Collections.Immutable;
using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class FullBoxEndRoundTests
{
    /// <summary>Verifies one or both full rounds, with the consumed box ends replaced by tangent semicylinders.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_replace_each_consumed_end_with_one_semicylinder(bool both)
    {
        var source = await ReadStock(both);
        var snapshot = JsonSerializer.Serialize(source);
        var original = BrepConverter.ToKernel(source, validateTopology: true);
        await Assert.That(original.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        var radius = both ? 3d : 10d;
        var rounds = ReadRounds(both, radius);
        var accepted = BrepOperations.TryRoundSelectedEdges(source, rounds, out var portable, out var made);
        await Assert.That(accepted).IsTrue();
        var record = portable!;
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((6, 12, 8));
        await Assert.That(body.Tolerance).IsEqualTo(original.Tolerance);

        var length = both ? 14d : 80d;
        var height = both ? 10d : 20d;
        var ends = both ? 2 : 1;
        var section = length * 2 * radius - ends * (2 - Math.PI / 2) * radius * radius;
        var perimeter = 2 * length + 4 * radius - ends * (4 - Math.PI) * radius;
        var volume = body.GetVolume(1e-8);
        var area = body.GetSurfaceArea(1e-7);
        await Assert.That(volume).IsEqualTo(both ? 762.7433388227034 : 31141.592653525397).Within(1e-4);
        await Assert.That(area).IsEqualTo(both ? 501.04422698113115 : 6942.47779607685).Within(1e-4);
        await Assert.That(volume).IsEqualTo(section * height).Within(1e-4);
        await Assert.That(area).IsEqualTo(2 * section + height * perimeter).Within(1e-4);
        await Assert.That(InRegion(body, new(length - .1 * radius, radius, .37 * height), false)).IsTrue();
        await Assert.That(InRegion(body, new(length - .1 * radius, .07 * radius, .37 * height), true)).IsTrue();
        await Assert.That(InRegion(body, new(.1 * radius, .07 * radius, .37 * height), both)).IsTrue();

        await Assert.That(made.Length).IsEqualTo(ends);
        var walls = made.Select(id => body.GetFace(id).SurfaceLabel).OfType<CylinderFaceLabel>().ToArray();
        await Assert.That(walls.Length).IsEqualTo(ends);
        await Assert.That(walls.All(wall => wall.Radius == radius && Near(wall.Frame.Origin.Y, radius) &&
            Near(Math.Abs(wall.Frame.ZAxis.Z), 1))).IsTrue();
        var centers = walls.Select(wall => wall.Frame.Origin.X).Order().ToArray();
        double[] expected = both ? [radius, length - radius] : [length - radius];
        for (var i = 0; i < expected.Length; i++)
            await Assert.That(centers[i]).IsEqualTo(expected[i]).Within(1e-8);
        foreach (var wall in made)
            await Assert.That(CheckRoundRails(body, wall)).IsTrue();
        for (var i = 0; i < body.Edges.Length; i++)
            await Assert.That(body.TryBoundEdgeTrimGap(new(i), 1e-7, out _)).IsTrue();

        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(snapshot);
    }

    /// <summary>Verifies that a request larger than the exact full round leaves the original record intact.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_refuse_an_overlapping_end_round_without_reducing_its_radius(bool both)
    {
        var source = await ReadStock(both);
        var snapshot = JsonSerializer.Serialize(source);
        var radius = both ? 3.003 : 10.01;
        var accepted = BrepOperations.TryRoundSelectedEdges(source, ReadRounds(both, radius), out var body, out var made);
        await Assert.That(accepted).IsFalse();
        await Assert.That(body).IsNull();
        await Assert.That(made.IsEmpty).IsTrue();
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(snapshot);
    }

    /// <summary>Verifies that the full-round rebuild refuses a custom clock on an untouched edge and its paired trims.</summary>
    [Test]
    public async Task Should_leave_a_full_round_input_with_an_authored_nonunit_clock_intact()
    {
        var source = await ReadStock(false);
        const int unchangedEdge = 0;
        var original = BrepConverter.ToKernel(source, validateTopology: true);
        var stockEdge = source.Edges[unchangedEdge];
        var segment = (SegmentRecord)stockEdge.Curve;
        ImmutableArray<double> shiftedKnots = [2, 2, 4, 4];
        var shiftedEdge = stockEdge with
        {
            Curve = new SplineCurveRecord(1, [segment.Start, segment.End], shiftedKnots, []),
            Start = 2,
            End = 4,
        };
        var shiftedLoops = source.Loops.Select(loop => loop with
        {
            Trims = loop.Trims.Select(trim => trim.Edge != unchangedEdge ? trim : trim with
            {
                ParameterCurve = ((SplineCurve2dRecord)trim.ParameterCurve) with { Knots = shiftedKnots },
            }).ToImmutableArray(),
        }).ToImmutableArray();
        var stock = source with { Edges = source.Edges.SetItem(unchangedEdge, shiftedEdge), Loops = shiftedLoops };
        var snapshot = JsonSerializer.Serialize(stock);

        stock.ValidateTopology(requireMatchingTrimParameters: true);
        var input = BrepConverter.ToKernel(stock, validateTopology: true);
        var edge = input.GetEdge(new(unchangedEdge));
        await Assert.That(input.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(input.TryBoundEdgeTrimGap(new(unchangedEdge), 1e-8, out _)).IsTrue();
        await Assert.That(edge.Interval).IsEqualTo(new ParameterInterval(2, 4));
        await Assert.That(edge.Curve.Evaluate(3)).IsEqualTo(original.GetEdge(new(unchangedEdge)).Curve.Evaluate(.5));

        var accepted = BrepOperations.TryRoundSelectedEdges(stock, ReadRounds(false, 10), out var body, out var made);
        await Assert.That(accepted).IsFalse();
        await Assert.That(body).IsNull();
        await Assert.That(made.IsEmpty).IsTrue();
        await Assert.That(JsonSerializer.Serialize(stock)).IsEqualTo(snapshot);
    }

    private static BrepEdgeRound[] ReadRounds(bool both, double radius)
    {
        int[] ids = both ? [8, 10, 4, 6] : [10, 4];
        return Array.ConvertAll(ids, id => new BrepEdgeRound(new(id), radius));
    }

    private static bool CheckRoundRails(Brep body, BrepFaceId round)
    {
        var material = body.Shells.ToArray().Single(shell => body.GetRegion(shell.Region) is { IsExterior: false, IsVoid: false });
        var oriented = material.Faces.ToArray().ToDictionary(use => use.Face);
        var rails = 0;
        foreach (var id in body.GetFaceEdgeIds(round))
        {
            var edge = body.GetEdge(id);
            var start = body.GetVertex(edge.StartVertex!.Value).Point;
            var end = body.GetVertex(edge.EndVertex!.Value).Point;
            if (start.Z == end.Z)
                continue;
            rails++;
            var uses = body.GetRadialEdgeUses(id);
            if (uses is not [var first, var second] ||
                !body.TryGetEdgeUseFaceFrame(first, edge.Interval.Midpoint, oriented[first.Face], out var a) ||
                !body.TryGetEdgeUseFaceFrame(second, edge.Interval.Midpoint, oriented[second.Face], out var b) ||
                a.Normal.Direction.Dot(b.Normal.Direction) < 1 - 1e-10)
                return false;
        }
        return rails == 2;
    }

    private static async Task<BrepRecord> ReadStock(bool both)
    {
        var archive = both ? "199-fillet-uses-up-end-face.bodies.json.gz" : "4782-fillet-full-round-two-end-verticals.bodies.json.gz";
        var sha = both ? "AB9334112591C8EDF9F2B28201A4A3BB1B08FE7CA375D8080B9CA77ED15B09C6" :
            "40A22EE94C2F819812B6CDC6B81DC85A9FCA0E1B779393D6E48D6B428D61AE26";
        var bytes = await File.ReadAllBytesAsync(Path.Combine(AppContext.BaseDirectory, "Reference", archive));
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(bytes))).IsEqualTo(sha);
        using var memory = new MemoryStream(bytes);
        using var gzip = new GZipStream(memory, CompressionMode.Decompress);
        using var json = await JsonDocument.ParseAsync(gzip);
        var source = BrepConverter.FromSolidCoreRecord(json.RootElement.GetProperty("b2"));
        source.ValidateTopology(requireMatchingTrimParameters: true);
        return source;
    }

    private static bool InRegion(Brep body, Point3d point, bool exterior) =>
        body.ClassifyPoint(point, includeBoundary: false).Region is { } id &&
        body.GetRegion(id).IsExterior == exterior && (exterior || !body.GetRegion(id).IsVoid);

    private static bool Near(double first, double last) => Math.Abs(first - last) <= 1e-8;
}
