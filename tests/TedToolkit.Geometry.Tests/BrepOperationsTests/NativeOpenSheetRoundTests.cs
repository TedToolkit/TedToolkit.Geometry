// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class NativeOpenSheetRoundTests
{
    /// <summary>Rounds the pinned WR-696 open strip through both public entries and retains its two free outer rulings.</summary>
    [Test]
    public async Task Should_round_the_native_two_wall_sheet_without_cutting_material()
    {
        var source = CreateSheet();
        var guide = FindEdge(source, new(10, 0, 5));
        var original = BrepConverter.ToRecordWithRadialUses(source);
        var snapshot = JsonSerializer.Serialize(original);

        var inserted = ExactRoundBuilder.TryInsertOpenRound(source, guide, 1, out var direct, out var directRound);
        var published = BrepOperations.TryRoundSelectedEdges(original, [new(guide, 1)], out var output, out var faces);

        await Assert.That(inserted).IsTrue();
        await Assert.That(published).IsTrue();
        await Assert.That(faces.Length).IsEqualTo(1);
        await Assert.That(JsonSerializer.Serialize(original)).IsEqualTo(snapshot);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(source))).IsEqualTo(snapshot);
        var kernel = direct ?? throw new InvalidOperationException("The Kernel returned no rounded sheet.");
        await CheckResult(kernel, directRound);
        await CheckResult(ReadStrict(output!), faces[0]);
        foreach (var point in new Point3d[] { new(0, 0, 5), new(10, 10, 5) })
        {
            var before = source.GetEdge(FindEdge(source, point));
            var after = kernel.GetEdge(FindEdge(kernel, point));
            await Assert.That(ReferenceEquals(after.Curve, before.Curve)).IsTrue();
            await Assert.That(after.Interval).IsEqualTo(before.Interval);
        }
    }

    /// <summary>Retains authored tolerance at an unchanged outside edge and vertex through strict portable publication.</summary>
    [Test]
    public async Task Should_keep_the_authored_outer_ruling_and_vertex_zones()
    {
        var source = CreateSheet();
        var guide = FindEdge(source, new(10, 0, 5));
        var outer = FindEdge(source, new(0, 0, 5));
        var station = source.GetEdge(outer).StartVertex!.Value;
        var original = BrepConverter.ToRecordWithRadialUses(source);
        var authored = original with
        {
            Edges = original.Edges.SetItem(outer.Index, original.Edges[outer.Index] with { Tolerance = 2e-6 }),
            Vertices = original.Vertices.SetItem(station.Index, original.Vertices[station.Index] with { Tolerance = 4e-6 }),
        };

        var accepted = BrepOperations.TryRoundSelectedEdges(authored, [new(guide, 1)], out var output, out _);

        await Assert.That(accepted).IsTrue();
        var body = ReadStrict(output!);
        var edge = body.GetEdge(FindEdge(body, new(0, 0, 5)));
        await Assert.That(edge.Tolerance).IsEqualTo(2e-6);
        await Assert.That(edge.Interval).IsEqualTo(source.GetEdge(outer).Interval);
        var vertex = body.GetVertex(edge.StartVertex!.Value);
        await Assert.That(vertex.Point).IsEqualTo(source.GetVertex(station).Point);
        await Assert.That(vertex.Tolerance).IsEqualTo(4e-6);
    }

    /// <summary>Preserves the existing single-face boundary refusal for a free ruling of the same open strip.</summary>
    [Test]
    public async Task Should_refuse_a_free_sheet_ruling_with_one_owner()
    {
        var source = CreateSheet();
        var free = FindEdge(source, new(0, 0, 5));
        var original = BrepConverter.ToRecordWithRadialUses(source);

        var direct = ExactRoundBuilder.TryInsertOpenRound(source, free, 1, out var kernel, out _);
        var accepted = BrepOperations.TryRoundSelectedEdgesWithRefusal(original, [new(free, 1)],
            out var output, out var faces, out var refusal);

        await Assert.That(direct).IsFalse();
        await Assert.That(kernel).IsNull();
        await Assert.That(accepted).IsFalse();
        await Assert.That(output).IsNull();
        await Assert.That(faces.Length).IsEqualTo(0);
        await Assert.That(refusal).IsEqualTo(new BrepSelectedRoundRefusal.NotBlendable(free, BrepSelectedRoundUnblendableReason.NotTwoFaces));
    }

    private static async Task CheckResult(Brep body, BrepFaceId round)
    {
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length, body.Loops.Length)).IsEqualTo((3, 10, 8, 3));
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((0, 0));
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.GetSurfaceArea(1e-9)).IsEqualTo(180 + 5 * Math.PI).Within(1e-6);
        await Assert.That(body.GetFaceArea(round, 1e-9)).IsEqualTo(5 * Math.PI).Within(1e-7);
        var diagonal = Math.Sqrt(.5);
        await Assert.That(body.TryGetFaceParametersAtPoint(round, new(9 + diagonal, 1 - diagonal, 5), 1e-8, out _)).IsTrue();

        var boundary = 0;
        var shared = 0;
        for (var i = 0; i < body.Edges.Length; i++)
        {
            var uses = body.GetRadialEdgeUses(new(i)).ToArray();
            if (uses.Length == 1)
            {
                boundary++;
                continue;
            }
            shared++;
            await Assert.That(uses.Length).IsEqualTo(2);
            await Assert.That(uses.Count(use => use.Face == round)).IsEqualTo(1);
            await Assert.That(Direction(body, uses[0]) != Direction(body, uses[1])).IsTrue();
        }
        await Assert.That(boundary).IsEqualTo(8);
        await Assert.That(shared).IsEqualTo(2);
        foreach (var point in new Point3d[] { new(9, 0, 5), new(10, 1, 5) })
            await Assert.That(body.GetRadialEdgeUses(FindEdge(body, point)).Length).IsEqualTo(2);
    }

    private static bool Direction(Brep body, BrepEdgeUseReference use) => use.IsUpper ^ body.GetFace(use.Face).FirstSideIsReversed;

    private static Brep ReadStrict(BrepRecord record)
    {
        var restored = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(record))!;
        restored.ValidateTopology(requireMatchingTrimParameters: true);
        return BrepConverter.ToKernel(restored, validateTopology: true);
    }

    private static BrepEdgeId FindEdge(Brep body, Point3d point) =>
        body.ClosestEdgeTo(point) is { Edge: { } edge, Distance: <= 1e-8 } ? edge :
            throw new InvalidOperationException("The expected ruling on the open strip is missing.");

    private static Brep CreateSheet()
    {
        var first = new LineSegment3d(new(0, 0, 0), new(10, 0, 0)).ToBSplineCurve();
        var second = new LineSegment3d(new(10, 0, 0), new(10, 10, 0)).ToBSplineCurve();
        return BrepPrimitives.CreateLinearSweep([first, second], new(0, 0, 1), 10, capEnds: false);
    }
}
