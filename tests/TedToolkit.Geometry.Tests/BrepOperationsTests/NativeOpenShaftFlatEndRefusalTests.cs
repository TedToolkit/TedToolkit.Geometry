// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the round cases in solidcore-ops/tests/blend.rs for SolidCore #21938.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class NativeOpenShaftFlatEndRefusalTests
{
    [Test]
    [Arguments(false, 4d)]
    [Arguments(false, 5.05)]
    [Arguments(true, 4d)]
    [Arguments(true, 5.05)]
    public async Task Should_name_the_interior_peak_fit_on_the_original_selected_edge(bool oppositeSeam, double asked)
    {
        var (source, body, guide) = Original(oppositeSeam);
        var before = JsonSerializer.Serialize(source);
        var edgeTolerance = body.GetEdge(guide).Tolerance;
        var cos = Math.Cos(8 * Math.PI / 180);
        var expected = 8 * cos / (1 + cos) - 1000 * edgeTolerance;
        var selected = body.GetEdge(guide);
        var at = selected.Curve.Evaluate(selected.Interval.Midpoint);
        var success = BrepOperations.TryRoundSelectedEdgesWithRefusal(source, [new(guide, asked)],
            out var refused, out var faces, out var reason);
        await Assert.That(success).IsFalse();
        await Assert.That(refused).IsNull();
        await Assert.That(faces.Length).IsEqualTo(0);
        if (reason is not BrepSelectedRoundRefusal.EndPastSideEdge fit)
            throw new InvalidOperationException("The open fillet must return a sized end-past-side-edge refusal.");
        await Assert.That(fit.Edge).IsEqualTo(guide);
        await Assert.That(fit.EdgeMidpoint).IsEqualTo(new Coordinate3(at.X, at.Y, at.Z));
        await Assert.That(fit.FitRadius).IsEqualTo(expected).Within(1e-11);
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(before);
        if (asked == 4)
        {
            if (!BrepOperations.TryRoundSelectedEdgesWithRefusal(source, [new(guide, fit.FitRadius)], out var fixedBody,
                    out var added, out var again))
                throw new InvalidOperationException("The exact named radius must close on the unchanged portable stock.");
            await Assert.That(again).IsNull();
            await Assert.That(added.Length).IsEqualTo(1);
            var result = ReadStrict(fixedBody);
            await Assert.That(result.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
            await Assert.That(result.CheckOutwardSolid().IsOutward).IsTrue();
            await Assert.That(result.GetVolume(1e-9)).IsLessThan(body.GetVolume(1e-9));
        }
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(body))).IsEqualTo(before);
    }

    [Test]
    public async Task Should_withhold_the_peak_for_an_unrelated_guide_and_an_in_range_radius()
    {
        var (_, body, guide) = Original(false);
        var other = new BrepEdgeId(Enumerable.Range(0, body.Edges.Length).Single(i =>
            body.GetEdge(new(i)).Curve is LineSegment3d && body.GetRadialEdgeUses(new(i)).ToArray()
                .Select(use => use.Face).Distinct().Count() == 1));
        foreach (var request in new BrepEdgeRound[] { new(other, 4), new(guide, 3) })
        {
            var named = ExactRoundBuilder.TryReadOpenShaftFlatEndFit(body, request, 1e-8, default,
                out var retry, out _, out var fit);
            await Assert.That(named).IsFalse();
            await Assert.That(retry).IsNull();
            await Assert.That(fit).IsEqualTo(0d);
        }
    }

    private static (BrepRecord Record, Brep Body, BrepEdgeId Guide) Original(bool oppositeSeam)
    {
        var angle = 8 * Math.PI / 180;
        var (sin, cos) = Math.SinCos(angle);
        if (!Frame3d.TryCreateOrthonormal(new(3 - 20 * sin, -20, -20 * cos), new(cos, 0, -sin), new(0, 1, 0), out var cut))
            throw new InvalidOperationException("The original cutter plane is required.");
        var phase = Frame3d.Identity;
        if (oppositeSeam && !Frame3d.TryCreateOrthonormal(default, new(-1, 0, 0), new(0, -1, 0), out phase))
            throw new InvalidOperationException("The opposite cylinder phase is required.");
        var cylinder = BrepConverter.ToRecordWithRadialUses(BrepPrimitives.CreateCylinder(phase, 5, 30));
        var cutter = BrepConverter.ToRecordWithRadialUses(BrepPrimitives.CreateBox(cut, 20, 40, 80));
        var stock = BrepOperations.Boolean(cylinder, cutter, BrepBooleanOperation.Difference)
            ?? throw new InvalidOperationException("The native open shaft subtraction must succeed.");
        var body = ReadStrict(stock);
        var x = 5 * Math.Cos(Math.PI / 6);
        if (body.ClosestEdgeTo(new Point3d(x, 2.5, (x - 3) / Math.Tan(angle))) is not { Edge: { } guide, Distance: < 1e-8 })
            throw new InvalidOperationException("The original positional pick must locate the open fillet guide.");
        return (stock, body, guide);
    }

    private static Brep ReadStrict(BrepRecord record)
    {
        var parsed = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(record))
            ?? throw new InvalidOperationException("The B-rep must survive exchange.");
        BrepConverter.ValidateRecord(parsed);
        parsed.ValidateTopology(requireMatchingTrimParameters: true);
        return BrepConverter.ToKernel(parsed, validateTopology: true);
    }
}
