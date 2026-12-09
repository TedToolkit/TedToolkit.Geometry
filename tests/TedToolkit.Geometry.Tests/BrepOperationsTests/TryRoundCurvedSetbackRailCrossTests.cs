// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the native RailsCross capture from issue_2343_curved_setback.rs.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class TryRoundCurvedSetbackRailCrossTests
{
    /// <summary>Reports a local rail-crossing lower limit with the original corner and limiting guide.</summary>
    [Test]
    public async Task Should_report_the_local_rail_crossing_limit_and_original_corner()
    {
        var path = Path.Combine(AppContext.BaseDirectory, "Reference", "setback_short_limits.solidcore.json");
        await using var file = File.OpenRead(path);
        using var archive = await JsonDocument.ParseAsync(file);
        var observations = archive.RootElement.GetProperty("observations");
        var zones = observations.GetProperty("source-edge-tolerances");
        var expected = observations.GetProperty("rails-cross");
        var raw = archive.RootElement.GetProperty("records").GetProperty("prism-raw");
        var input = BrepConverter.FromSolidCoreRecord(raw);
        input = input with { Edges = [.. input.Edges.Select((edge, id) => edge with { Tolerance = zones[id].GetDouble() })] };
        var before = JsonSerializer.Serialize(input);
        var vertex = new BrepVertexId(0);
        BrepEdgeRound[] rounds = [new(new(1), 2), new(new(5), 2.5), new(new(0), 3)];
        var rawPoint = raw.GetProperty("vertices")[vertex.Index].GetProperty("point");
        var corner = new Coordinate3(rawPoint[0].GetDouble(), rawPoint[1].GetDouble(), rawPoint[2].GetDouble());
        await Assert.That(input.Vertices[vertex.Index].Point).IsEqualTo(corner);

        var request = expected[0].GetDouble();
        var accepted = BrepOperations.TryRoundCurvedSetback(input, vertex, rounds, request, out var rounded, out var refusal,
            expected[2].GetDouble());
        await Assert.That(accepted).IsFalse();
        await Assert.That(rounded).IsNull();
        var report = refusal ?? throw new InvalidOperationException("The local crossing must report its lower limit.");
        var (reportedVertex, limit) = report;
        await Assert.That(reportedVertex).IsEqualTo(vertex);
        await Assert.That(report.CornerPoint).IsEqualTo(corner);
        await Assert.That(report.BuildsAtLimit is false).IsTrue();
        await Assert.That(limit.Kind).IsEqualTo(CurvedSetbackLimitKind.RailsCross);
        await Assert.That(limit.Edge).IsEqualTo(rounds[1].Edge);
        await Assert.That(limit.Face).IsNull();
        await Assert.That(limit.Distance).IsGreaterThan(request);
        await Assert.That(limit.Distance).IsEqualTo(expected[1].GetDouble()).Within(1e-9);
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(before);
    }
}
