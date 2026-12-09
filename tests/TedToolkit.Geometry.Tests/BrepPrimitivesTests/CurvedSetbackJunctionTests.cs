// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Uses the plain and bored stock from issue_2343_curved_setback.rs's rail-limit regressions.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed class CurvedSetbackJunctionTests
{
    /// <summary>Reports the tighter far cut and retries at that station on plain and bored stock.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_report_remote_rails_before_guide_room_and_retry_the_reported_limit(bool bored)
    {
        const double fit = 4e-5;
        var fixture = bored ? "setback_face_limits.solidcore.json" : "setback_rail_limits.solidcore.json";
        var path = Path.Combine(AppContext.BaseDirectory, "Reference", fixture);
        await using var file = File.OpenRead(path);
        using var archive = await JsonDocument.ParseAsync(file);
        var observations = archive.RootElement.GetProperty("observations");
        var native = archive.RootElement.GetProperty("records").GetProperty(bored ? "spring-leaves-raw" : "shallow-raw");
        var zones = observations.GetProperty(bored ? "spring-leaves-edge-tolerances" : "source-edge-tolerances");
        var input = BrepConverter.FromSolidCoreRecord(native);
        input = input with { Edges = [.. input.Edges.Select((edge, id) => edge with { Tolerance = zones[id].GetDouble() })] };
        BrepConverter.ValidateRecord(input);
        var stock = BrepConverter.ToKernel(input, validateTopology: true);
        var before = JsonSerializer.Serialize(input);
        BrepEdgeRound[] rounds = [new(new(4), 1), new(new(0), 1.5), new(new(3), 2)];
        var vertex = new BrepVertexId(1);
        await Assert.That(stock.GetVertex(vertex).Point.OffsetFrom(new(8, 6, 20)).Length).IsLessThanOrEqualTo(1e-13);
        await Assert.That(stock.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();

        var expected = bored
            ? 6 + Math.Sqrt(15) - 1000 * input.Edges[rounds[0].Edge.Index].Tolerance
            : observations.GetProperty("past-rails")[1].GetDouble();
        double[] requests = bored ? [12.0, 15.0] : [observations.GetProperty("past-rails")[0].GetDouble(), 12.0, 15.0];
        var tooLong = requests[0];
        var accepted = BrepOperations.TryRoundCurvedSetback(input, vertex, [rounds[0], rounds[1], rounds[1]], tooLong,
            out var invalid, out var invalidRefusal, fit);
        await Assert.That(accepted).IsFalse();
        await Assert.That(invalid).IsNull();
        await Assert.That(invalidRefusal).IsNull();

        double? retryAt = null;
        foreach (var request in requests)
        {
            accepted = BrepOperations.TryRoundCurvedSetback(input, vertex, rounds, request, out var absent, out var refusal, fit);
            await Assert.That(accepted).IsFalse();
            await Assert.That(absent).IsNull();
            var report = refusal ?? throw new InvalidOperationException("A tighter remote cut must take priority over the guide limit.");
            await Assert.That(report.Vertex).IsEqualTo(vertex);
            await Assert.That(report.Limit.Kind).IsEqualTo(CurvedSetbackLimitKind.PastRails);
            await Assert.That(report.Limit.Edge).IsEqualTo(rounds[0].Edge);
            await Assert.That(report.Limit.Face).IsNull();
            await Assert.That(report.Limit.Distance).IsEqualTo(expected).Within(1e-9);
            if (request >= 12)
            {
                if (retryAt is { } earlier)
                    await Assert.That(report.Limit.Distance).IsEqualTo(earlier);
                retryAt = report.Limit.Distance;
            }
        }

        var station = retryAt ?? throw new InvalidOperationException("The reported rail limit must be available for retry.");
        var closed = BrepOperations.TryRoundCurvedSetback(input, vertex, rounds, station,
            out var rounded, out var retryRefusal, fit);
        if (bored)
        {
            await Assert.That(closed).IsFalse();
            await Assert.That(rounded).IsNull();
            var obstructed = retryRefusal ?? throw new InvalidOperationException("The bore must limit the retry.");
            await Assert.That(obstructed.Vertex).IsEqualTo(vertex);
            await Assert.That(obstructed.Limit.Kind).IsEqualTo(CurvedSetbackLimitKind.SpringLeaves);
            await Assert.That(obstructed.Limit.Edge).IsEqualTo(new BrepEdgeId(5));
            await Assert.That(obstructed.Limit.Face).IsEqualTo(new BrepFaceId(1));
            await Assert.That(obstructed.Limit.Distance).IsEqualTo(observations.GetProperty("spring-leaves")[1].GetDouble()).Within(fit);
            await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(before);
            return;
        }
        await Assert.That(closed).IsTrue();
        await Assert.That(retryRefusal).IsNull();
        var result = rounded ?? throw new InvalidOperationException("The recorded rail limit must close on the plain D-prism.");

        var serialized = JsonSerializer.Serialize(result);
        var plan = JsonSerializer.Deserialize<BrepRecord>(serialized) ?? throw new InvalidOperationException("The sewn solid did not retain its Record.");
        BrepConverter.ValidateRecord(plan);
        var decoded = BrepConverter.ToKernel(plan, validateTopology: true);
        var decodedFull = decoded.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(decodedFull.IsValid).IsTrue().Because(string.Join(" | ", decodedFull.Findings));
        await Assert.That((decoded.Faces.Length, decoded.Edges.Length, decoded.Vertices.Length)).IsEqualTo((13, 30, 19));
        await Assert.That(decoded.Tolerance).IsEqualTo(stock.Tolerance);
        await Assert.That(decoded.GetVolume(1e-7)).IsEqualTo(5904.524184123207).Within(2e-4);
        await Assert.That(plan.Faces.Count(face => face.SurfaceLabel is SetbackCornerDefinitionRecord)).IsEqualTo(6);

        var inputVertices = input.Vertices.ToDictionary(item => item.Point);
        var inherited = plan.Vertices.Where(item => inputVertices.ContainsKey(item.Point)).ToArray();
        await Assert.That(inherited.Length).IsGreaterThan(0);
        foreach (var survivor in inherited)
        {
            var original = inputVertices[survivor.Point];
            await Assert.That(original.Tolerance).IsGreaterThan(0);
            await Assert.That(survivor.Tolerance).IsEqualTo(original.Tolerance);
            await Assert.That(survivor.MassAttribute).IsEqualTo(original.MassAttribute);
        }
        var generatedZones = plan.Vertices.Where(item => !inputVertices.ContainsKey(item.Point) && item.Tolerance > 0).ToArray();
        await Assert.That(generatedZones.Length).IsGreaterThan(0);
        await Assert.That(generatedZones.Max(item => item.Tolerance)).IsLessThan(1e-12);
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(before);
    }
}
