// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the two support-face limits from issue_2343_curved_setback.rs and the native run_face_limits capture.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class TryRoundCurvedSetbackFaceLimitTests
{
    /// <summary>Reports the bore's limiting edge and support face and keeps the bore when retried at the certified distance.</summary>
    [Test]
    [Arguments("spring-leaves", CurvedSetbackLimitKind.SpringLeaves)]
    [Arguments("piece-holds-edge", CurvedSetbackLimitKind.PieceHoldsEdge)]
    public async Task Should_report_the_bore_clearance_and_keep_the_bore_on_retry(string key, CurvedSetbackLimitKind kind)
    {
        var path = Path.Combine(AppContext.BaseDirectory, "Reference", "setback_face_limits.solidcore.json");
        await using var file = File.OpenRead(path);
        using var archive = await JsonDocument.ParseAsync(file);
        var observations = archive.RootElement.GetProperty("observations");
        var expected = observations.GetProperty(key);
        var zones = observations.GetProperty(key + "-edge-tolerances");
        var input = BrepConverter.FromSolidCoreRecord(archive.RootElement.GetProperty("records").GetProperty(key + "-raw"));
        input = input with { Edges = [.. input.Edges.Select((edge, id) => edge with { Tolerance = zones[id].GetDouble() })] };
        var before = JsonSerializer.Serialize(input);
        var vertex = new BrepVertexId(1);
        BrepEdgeRound[] rounds = [new(new(4), 1), new(new(0), 1.5), new(new(3), 2)];
        var fit = expected[2].GetDouble();

        var accepted = BrepOperations.TryRoundCurvedSetback(input, vertex, rounds, expected[0].GetDouble(),
            out var absent, out var refusal, fit);
        await Assert.That(accepted).IsFalse();
        await Assert.That(absent).IsNull();
        var report = refusal ?? throw new InvalidOperationException("The request must report the boundary that limits the setback.");
        await Assert.That(report.Vertex).IsEqualTo(vertex);
        await Assert.That(report.Limit.Kind).IsEqualTo(kind);
        await Assert.That(report.Limit.Edge).IsEqualTo(new BrepEdgeId(5));
        await Assert.That(report.Limit.Face).IsEqualTo(new BrepFaceId(1));
        await Assert.That(report.Limit.Distance).IsEqualTo(expected[1].GetDouble()).Within(1e-9);

        var tooFar = BrepOperations.TryRoundCurvedSetback(input, vertex, rounds, report.Limit.Distance + fit,
            out var tooFarResult, out _, fit);
        await Assert.That(tooFar).IsFalse();
        await Assert.That(tooFarResult).IsNull();

        var retried = BrepOperations.TryRoundCurvedSetback(input, vertex, rounds, report.Limit.Distance,
            out var rounded, out var retryRefusal, fit);
        await Assert.That(retried).IsTrue();
        await Assert.That(retryRefusal).IsNull();
        var record = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(rounded)) ??
            throw new InvalidOperationException("Retry must return a portable solid.");
        BrepConverter.ValidateRecord(record);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        var full = body.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(full.IsValid).IsTrue().Because(string.Join(" | ", full.Findings));
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((14, 33, 21));

        const double precision = 1e-8;
        var x = expected[3].GetDouble();
        var y = expected[4].GetDouble();
        var radius = expected[5].GetDouble();
        bool MatchesBore(Coordinate3 center, double r) =>
            double.Hypot(center.X - x, center.Y - y) <= precision && Math.Abs(r - radius) <= precision;

        var supportCount = record.Faces.Count(face => face.SurfaceLabel is CylinderSurfaceRecord cylinder &&
            MatchesBore(cylinder.Frame.Origin, cylinder.Radius) &&
            Math.Abs(cylinder.Frame.XAxis.Z) <= precision && Math.Abs(cylinder.Frame.YAxis.Z) <= precision);
        await Assert.That(supportCount).IsEqualTo(1);

        var rims = record.Edges.Select((edge, id) => (edge.CurveLabel, Id: new BrepEdgeId(id)))
            .Where(item => item.CurveLabel is CircleRecord circle && MatchesBore(circle.Center, circle.Radius))
            .Select(item => ((CircleRecord)item.CurveLabel!, item.Id)).OrderBy(item => item.Item1.Center.Z).ToArray();
        await Assert.That(rims.Length).IsEqualTo(2);
        for (var i = 0; i < rims.Length; i++)
        {
            var (circle, id) = rims[i];
            var height = 20 * i;
            await Assert.That(circle.Center.Z).IsEqualTo(height).Within(precision);
            var edge = body.GetEdge(id);
            for (var j = 0; j <= 16; j++)
            {
                var point = edge.Curve.Evaluate(double.Lerp(edge.Interval.Min, edge.Interval.Max, j / 16.0));
                var residual = double.Hypot(double.Hypot(point.X - x, point.Y - y) - radius, point.Z - height);
                await Assert.That(residual).IsLessThanOrEqualTo(precision);
            }
        }

        var center = body.ClassifyPoint(new(x, y, 10), includeBoundary: false);
        var exterior = center.Region is { } region && body.GetRegion(region).IsExterior;
        await Assert.That(exterior).IsTrue();
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(before);
    }
}
