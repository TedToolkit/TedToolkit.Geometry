// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class NativeThinWallBoxRoundTests
{
    private const double NativeZone = 1e-5;
    private static readonly double ContactRadius = 4 + 2 * Math.Sqrt(2);

    /// <summary>Rounds the exterior roof edge of the pinned WR-707 stock and preserves the open rectangular cavity.</summary>
    [Test]
    [Arguments(5d)]
    [Arguments(6.81842712474619)]
    public async Task Should_round_the_roof_while_the_hollow_stays_closed_above_the_mouth(double radius)
    {
        var (input, guide) = Stock();
        var before = JsonSerializer.Serialize(input);

        var accepted = BrepOperations.TryRoundSelectedEdges(input, [new(guide, radius)], out var rounded, out var made);

        await Assert.That(accepted).IsTrue();
        await Assert.That(made.Length).IsEqualTo(1);
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(before);
        var portable = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(rounded))!;
        portable.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(portable, validateTopology: true);
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((12, 27, 18));
        var cylinder = body.GetFace(made[0]).SurfaceLabel as CylinderFaceLabel;
        await Assert.That(cylinder).IsNotNull();
        await Assert.That(cylinder!.Radius).IsEqualTo(radius).Within(1e-10);
        var expected = 39552 - (1 - Math.PI / 4) * radius * radius * 104;
        await Assert.That(body.GetVolume(1e-9)).IsEqualTo(expected).Within(1e-5);

        var stock = BrepConverter.ToKernel(input, validateTopology: true);
        var held = ReadOpeningAndCavity(stock);
        var retained = ReadOpeningAndCavity(body);
        await Assert.That(held.Length).IsEqualTo(6);
        await Assert.That(retained.Length).IsEqualTo(6);
        foreach (var face in held)
            await Assert.That(retained.Count(candidate => candidate.SetEquals(face))).IsEqualTo(1);
        await Assert.That(body.Faces.ToArray().Single(face => face.Loops.Length == 2).Plane).IsNotNull();

        var originalCarriers = ReadCavityCarriers(stock);
        var retainedCarriers = ReadCavityCarriers(body);
        await Assert.That(originalCarriers.Length).IsEqualTo(12);
        await Assert.That(originalCarriers.Count(entry => entry.Clock != new ParameterInterval(0, 1))).IsEqualTo(4);
        await Assert.That(retainedCarriers).IsEquivalentTo(originalCarriers);
    }

    /// <summary>Reports the open fit at the native R7 hollow breakthrough and retains the refused input.</summary>
    [Test]
    [Arguments(0d, NativeZone)]
    [Arguments(NativeZone, NativeZone)]
    [Arguments(2 * NativeZone, 2 * NativeZone)]
    public async Task Should_report_the_hollow_breakthrough_with_the_selected_edge_and_safe_fit(double edgeZone, double fitZone)
    {
        var (input, guide) = Stock();
        input = input with { Edges = input.Edges.SetItem(guide.Index, input.Edges[guide.Index] with { Tolerance = edgeZone }) };
        var before = JsonSerializer.Serialize(input);

        var accepted = BrepOperations.TryRoundSelectedEdgesWithRefusal(input, [new(guide, 7)], out var result,
            out var faces, out var refusal);

        await Assert.That(accepted).IsFalse();
        await Assert.That(result).IsNull();
        await Assert.That(faces.Length).IsEqualTo(0);
        var breakthrough = refusal as BrepSelectedRoundRefusal.BreaksThrough;
        await Assert.That(breakthrough).IsNotNull();
        await Assert.That(breakthrough!.Edge).IsEqualTo(guide);
        await Assert.That(breakthrough.FitRadius).IsEqualTo(ContactRadius - 1000 * fitZone).Within(1e-10);
        await Assert.That(breakthrough.FitRadius < ContactRadius).IsTrue();
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(before);
    }

    /// <summary>Keeps R7 available on the same exterior roof edge when the cavity is absent.</summary>
    [Test]
    public async Task Should_keep_the_outer_box_round_when_no_hollow_is_present()
    {
        var outer = Outer();
        var guide = outer.ClosestEdgeTo(new(0, 32, 42))!.Value.Edge!.Value;
        var input = BrepConverter.ToRecordWithRadialUses(outer);

        var accepted = BrepOperations.TryRoundSelectedEdgesWithRefusal(input, [new(guide, 7)], out var rounded,
            out var faces, out var refusal);

        await Assert.That(accepted).IsTrue();
        await Assert.That(rounded).IsNotNull();
        await Assert.That(faces.Length).IsEqualTo(1);
        await Assert.That(refusal).IsNull();
    }

    private static (BrepRecord Input, BrepEdgeId Guide) Stock()
    {
        var inner = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(-50, -30, -1)), 100, 60, 41);
        var record = BrepOperations.Boolean(BrepConverter.ToRecordWithRadialUses(Outer()),
            BrepConverter.ToRecordWithRadialUses(inner), BrepBooleanOperation.Difference);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        var nearest = body.ClosestEdgeTo(new(0, 32, 42));
        if (nearest is not { Edge: { } edge, Distance: 0 })
            throw new InvalidOperationException("The WR-707 exterior roof edge was not found.");
        return (record, edge);
    }

    private static Brep Outer() =>
        BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(-52, -32, 0)), 104, 64, 42);

    private static (LineSegment3d Carrier, ParameterInterval Clock, double Zone)[] ReadCavityCarriers(Brep body)
    {
        Bounds3d bounds = new(-50, -30, 0, 50, 30, 40);
        return body.Edges.ToArray().Where(edge =>
                bounds.Contains(body.GetVertex(edge.StartVertex!.Value).Point) &&
                bounds.Contains(body.GetVertex(edge.EndVertex!.Value).Point))
            .Select(edge => ((LineSegment3d)edge.Curve, edge.Interval, edge.Tolerance)).ToArray();
    }

    private static HashSet<Point3d>[] ReadOpeningAndCavity(Brep body)
    {
        var held = new List<HashSet<Point3d>>();
        for (var i = 0; i < body.Faces.Length; i++)
        {
            var face = new BrepFaceId(i);
            var points = body.GetFaceEdgeIds(face).SelectMany(id =>
            {
                var edge = body.GetEdge(id);
                return new[] { body.GetVertex(edge.StartVertex!.Value).Point, body.GetVertex(edge.EndVertex!.Value).Point };
            }).ToHashSet();
            if (body.GetFace(face).Loops.Length == 2 || points.All(point => Math.Abs(point.X) <= 50 && Math.Abs(point.Y) <= 30))
                held.Add(points);
        }
        return [.. held];
    }
}
