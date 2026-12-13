// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the radius-five open tube round in solidcore-ops/tests/blend.rs (core #3429).

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class NativeOpenTubeRoundTests
{
    private const double Radius = 5;
    private const double Tolerance = 1e-8;

    [Test]
    public async Task Should_round_the_open_tube_ruling_and_preserve_the_independent_closed_rims()
    {
        var input = ReadStock(35, 15);
        var snapshot = JsonSerializer.Serialize(input);
        var source = BrepConverter.ToKernel(input, validateTopology: true);
        await Assert.That(source.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        var guide = Pick(source);
        var area = source.GetSurfaceArea(1e-9) - 2 * Radius * 10 + Math.PI / 2 * Radius * 10;
        await Assert.That(ExactRoundBuilder.TryInsertOpenRound(source, guide, Radius, out var kernel, out var face, Tolerance)).IsTrue();
        if (kernel is null)
            throw new InvalidOperationException("The kernel must form a free-ended cylindrical round.");
        await Assert.That(kernel.GetSurfaceArea(1e-9)).IsEqualTo(area).Within(area * 1e-9);

        await Assert.That(BrepOperations.TryRoundSelectedEdges(input, [new(guide, Radius)], out var published, out var added,
            out var refusal)).IsTrue();
        await Assert.That(refusal).IsNull();
        await Assert.That(added.Single()).IsEqualTo(face);
        await Assert.That(face).IsEqualTo(new BrepFaceId(source.Faces.Length));
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(snapshot);
        if (published is null)
            throw new InvalidOperationException("The portable round must publish its strict sheet result.");
        var exchange = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(published)) ??
            throw new InvalidOperationException("The round must survive portable exchange.");
        BrepConverter.ValidateRecord(exchange);
        exchange.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(exchange, validateTopology: true);
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((0, 0));
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length, body.Loops.Length, body.Shells.Length))
            .IsEqualTo((6, 18, 12, 6, 2));
        await Assert.That(body.GetSurfaceArea(1e-9)).IsEqualTo(area).Within(area * 1e-9);
        var patch = body.GetFace(face);
        if (patch.SurfaceLabel is not CylinderFaceLabel cylinder)
            throw new InvalidOperationException("The round must retain its certified support cylinder.");
        await Assert.That(cylinder.Radius).IsEqualTo(Radius);
        await Assert.That(cylinder.Frame.Origin).IsEqualTo(new Point3d(Radius, Radius, 0));
        for (var i = 0; i <= 16; i++)
            await CheckSectionPoint(patch.Surface.Evaluate(i / 16d, .5), 5);

        var rims = 0;
        var rails = 0;
        foreach (var id in body.GetFaceEdgeIds(face))
        {
            await Assert.That(body.TryBoundEdgeTrimGap(id, Tolerance, out _)).IsTrue();
            var uses = body.GetRadialEdgeUses(id).ToArray();
            if (uses is [_])
            {
                rims++;
                var edge = body.GetEdge(id);
                if (edge.Curve is not BSplineCurve { Degree: 2, Weights: [1, var weight, 1] })
                    throw new InvalidOperationException("Each free rim must be a rational quarter with the wall's clock.");
                await Assert.That(weight).IsEqualTo(Math.Sqrt(.5));
                await Assert.That(edge.Interval).IsEqualTo(new ParameterInterval(0, 1));
                var z = edge.Curve.Evaluate(edge.Interval.Min).Z;
                await Assert.That(z is 0 or 10).IsTrue();
                await CheckSectionPoint(edge.Curve.Evaluate(edge.Interval.Midpoint), z);
            }
            else if (uses is [var first, var second])
            {
                rails++;
                var firstFace = body.GetFace(first.Face);
                var secondFace = body.GetFace(second.Face);
                if (!body.TryGetFaceNormalAtEdge(new(first.Face, firstFace.FirstSideIsReversed), id, out var a) ||
                    !body.TryGetFaceNormalAtEdge(new(second.Face, secondFace.FirstSideIsReversed), id, out var b))
                    throw new InvalidOperationException("Both original-use frames must certify a tangent join.");
                await Assert.That(a.Normal.Direction.Dot(b.Normal.Direction)).IsEqualTo(1d).Within(1e-12);
            }
        }
        await Assert.That((rails, rims)).IsEqualTo((2, 2));

        var oldGuide = source.GetEdge(guide);
        var clipped = 0;
        for (var i = 0; i < source.Edges.Length; i++)
        {
            var id = new BrepEdgeId(i);
            if (id == guide)
                continue;
            var held = source.GetEdge(id);
            var atStart = held.StartVertex == oldGuide.StartVertex || held.StartVertex == oldGuide.EndVertex;
            var atEnd = held.EndVertex == oldGuide.StartVertex || held.EndVertex == oldGuide.EndVertex;
            if (!atStart && !atEnd)
            {
                await Assert.That(JsonSerializer.Serialize(exchange.Edges[i])).IsEqualTo(JsonSerializer.Serialize(input.Edges[i]));
                continue;
            }
            clipped++;
            var edge = body.GetEdge(id);
            var interval = atStart ? new ParameterInterval(Radius / 80, 1) : new(0, 1 - Radius / 80);
            await Assert.That(edge.Interval).IsEqualTo(interval);
            await Assert.That(JsonSerializer.Serialize(CurveConverter.ToRecord(edge.Curve)))
                .IsEqualTo(JsonSerializer.Serialize(CurveConverter.ToRecord(held.Curve)));
            var use = source.GetRadialEdgeUses(id).ToArray().Single();
            await Assert.That(body.GetRadialEdgeUses(id).ToArray().Single()).IsEqualTo(use);
            var oldTrim = source.GetLoop(source.GetFace(use.Face).Loops[use.LoopIndex]).GetTrim(use.TrimIndex).ParameterCurve;
            var trim = body.GetLoop(body.GetFace(use.Face).Loops[use.LoopIndex]).GetTrim(use.TrimIndex).ParameterCurve;
            await Assert.That((trim.DomainStart, trim.DomainEnd)).IsEqualTo((interval.Min, interval.Max));
            foreach (var station in new[] { interval.Min, interval.Midpoint, interval.Max })
                await Assert.That(trim.Evaluate(station)).IsEqualTo(oldTrim.Evaluate(station));
            await Assert.That(body.TryBoundEdgeTrimGap(id, Tolerance, out _)).IsTrue();
        }
        await Assert.That(clipped).IsEqualTo(4);

        var untouched = Enumerable.Range(0, input.Shells.Length).Single(i => input.Shells[i].Faces.Select(use => use.Face).Distinct().Count() == 1);
        var closedWall = input.Shells[untouched].Faces[0].Face;
        var closedRims = input.Faces[closedWall].Loops.Single();
        await Assert.That(JsonSerializer.Serialize(exchange.Shells[untouched])).IsEqualTo(JsonSerializer.Serialize(input.Shells[untouched]));
        await Assert.That(JsonSerializer.Serialize(exchange.Faces[closedWall])).IsEqualTo(JsonSerializer.Serialize(input.Faces[closedWall]));
        await Assert.That(JsonSerializer.Serialize(exchange.Loops[closedRims])).IsEqualTo(JsonSerializer.Serialize(input.Loops[closedRims]));
    }

    [Test]
    public async Task Should_refuse_a_crossing_closed_rim_and_round_the_same_stock_at_smaller_radius()
    {
        // A small circular tube intersects the radius-five arc on both sides of its midpoint.
        var midpoint = Radius - Radius * Math.Sqrt(.5);
        var input = ReadStock(midpoint, .25);
        var before = JsonSerializer.Serialize(input);
        var source = BrepConverter.ToKernel(input, validateTopology: true);
        await Assert.That(source.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        var guide = Pick(source);
        await Assert.That(ExactRoundBuilder.TryInsertOpenRound(source, guide, Radius, out var kernel, out _, Tolerance)).IsFalse();
        await Assert.That(kernel).IsNull();
        await Assert.That(BrepOperations.TryRoundSelectedEdges(input, [new(guide, Radius)], out var failed, out _)).IsFalse();
        await Assert.That(failed).IsNull();
        await Assert.That(ExactRoundBuilder.TryInsertOpenRound(source, guide, 2, out _, out _, Tolerance)).IsTrue();
        await Assert.That(BrepOperations.TryRoundSelectedEdges(input, [new(guide, 2)], out _, out _)).IsTrue();
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(before);
    }

    private static async Task CheckSectionPoint(Point3d point, double height)
    {
        await Assert.That(point.Z).IsEqualTo(height).Within(1e-12);
        await Assert.That(double.Hypot(point.X - Radius, point.Y - Radius)).IsEqualTo(Radius).Within(1e-12);
        await Assert.That(point.X >= -1e-12 && point.Y >= -1e-12 && point.X + point.Y <= Radius + 1e-12).IsTrue();
    }

    private static BrepRecord ReadStock(double center, double radius)
    {
        var square = BrepPrimitives.CreateLinearSweep([
            Line(0, 0, 80, 0), Line(80, 0, 80, 80), Line(80, 80, 0, 80), Line(0, 80, 0, 0),
        ], new(0, 0, 1), 10, capEnds: false);
        var circle = new CircularArc3d(new(Frame3d.Identity.Translate(new(center, center, 0)), radius), 0, Math.Tau).ToBSplineCurve();
        var inner = BrepPrimitives.CreateLinearSweep([circle], new(0, 0, 1), 10, capEnds: false);
        return BrepOperations.Sew([BrepConverter.ToRecordWithRadialUses(square), BrepConverter.ToRecordWithRadialUses(inner)], 1e-6).Body;

        static BSplineCurve Line(double x0, double y0, double x1, double y1) =>
            new LineSegment3d(new(x0, y0, 0), new(x1, y1, 0)).ToBSplineCurve();
    }

    private static BrepEdgeId Pick(Brep body) => body.ClosestEdgeTo(new(0, 0, 5))?.Edge ??
        throw new InvalidOperationException("The shared tube ruling must remain selectable.");
}
