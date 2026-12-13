// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the original cone pair in issue_19724_cone_rib_round.bodies.json.gz.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class NativeShortRibTopRoundTests
{
    [Test]
    public async Task The_original_cone_sector_should_round_and_read_back_as_one_exact_circle()
    {
        var native = await NativeShortRibConicalRimRoundTests.ReadArchivedBrep();
        var body = NativeShortRibConicalRimRoundTests.ReadStrict(native);
        var baseline = BrepConverter.ToRecordWithRadialUses(body);
        var original = JsonSerializer.Serialize(baseline);
        var edge = body.ClosestEdgeTo(new Point3d(26.743129, 33.353628, 0))?.Edge ??
            throw new InvalidOperationException("The native guide must pass through the rib's top corner.");
        await Assert.That(edge.Index).IsEqualTo(14);
        await Assert.That(body.Faces.ToArray().Count(f => f.SurfaceLabel is ExactRoundFaceLabel)).IsEqualTo(0);
        if (!ExactRoundBuilder.TryInsertOpenRound(body, edge, .5, out var rounded, out var face) ||
            !BrepOperations.TryRoundSelectedEdgesWithRefusal(native, [new(edge, .5)], out var record, out var ids, out var refusal) ||
            record is null)
            throw new InvalidOperationException("The ordinary kernel and portable selections must round the native rib top.");
        await Assert.That(ids.Length).IsEqualTo(1);
        await Assert.That(ids[0]).IsEqualTo(face);
        await Assert.That(refusal).IsNull();
        await Assert.That(face.Index).IsEqualTo(8);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(rounded))).IsEqualTo(JsonSerializer.Serialize(record));
        var restored = NativeShortRibConicalRimRoundTests.ReadStrict(record);
        await Assert.That((restored.Faces.Length, restored.Edges.Length, restored.Vertices.Length, restored.Loops.Length))
            .IsEqualTo((9, 18, 12, 10));
        await Assert.That(restored.IsManifoldSolid && restored.GetMaterialCensus() == (1, 0)).IsTrue();
        await Assert.That(restored.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(restored.CheckOutwardSolid().IsOutward).IsTrue();
        var faces = restored.Faces.ToArray();
        await Assert.That(faces.Count(f => f.SurfaceLabel is ExactRoundFaceLabel)).IsEqualTo(1);
        if (faces[face.Index].SurfaceLabel is not ExactRoundFaceLabel { Class: ExactRoundClass.Circle, Radius: .5 } circle)
            throw new InvalidOperationException("The portable face lost its defining cone contacts.");
        var form = faces[face.Index].NurbsForm;
        await Assert.That(ExactRoundBuilder.CertifyExactRoundForm(circle, form)).IsTrue();
        await Assert.That(JsonSerializer.Serialize(SurfaceConverter.ToRecord(circle.First.Form)))
            .IsEqualTo(JsonSerializer.Serialize(SurfaceConverter.ToRecord(body.GetFace(new(6)).NurbsForm)));
        await Assert.That(JsonSerializer.Serialize(SurfaceConverter.ToRecord(circle.Second.Form)))
            .IsEqualTo(JsonSerializer.Serialize(SurfaceConverter.ToRecord(body.GetFace(new(7)).NurbsForm)));
        var wrong = circle with { Second = circle.Second with { CenterOffset = -circle.Second.CenterOffset } };
        await Assert.That(ExactRoundBuilder.CertifyExactRoundForm(wrong, form)).IsFalse();
        foreach (var i in new[] { 1, 2, 12, 13 })
        {
            await Assert.That(JsonSerializer.Serialize(record.Edges[i].Curve)).IsEqualTo(JsonSerializer.Serialize(baseline.Edges[i].Curve));
            await Assert.That(record.Edges[i].End - record.Edges[i].Start < baseline.Edges[i].End - baseline.Edges[i].Start).IsTrue();
            if (baseline.Edges[i].Uses is not { Length: 2 } owners)
                throw new InvalidOperationException($"Original edge {i} must have both recorded owners.");
            foreach (var use in owners)
            {
                var loop = baseline.Faces[use.Face].Loops[use.LoopIndex];
                var oldTrim = baseline.Loops[loop].Trims[use.TrimIndex];
                var newTrim = record.Loops[loop].Trims.Single(t => t.Edge == i);
                await Assert.That(JsonSerializer.Serialize(newTrim.ParameterCurve)).IsEqualTo(JsonSerializer.Serialize(oldTrim.ParameterCurve));
            }
        }
        foreach (var i in new[] { 1, 2, 12, 13, 14, 15, 16, 17 })
            await Assert.That(restored.TryBoundEdgeTrimGap(new(i), 1e-8, out var bound) && bound <= 1e-8).IsTrue();
        await Assert.That(JsonSerializer.Serialize(record.Faces[1])).IsEqualTo(JsonSerializer.Serialize(baseline.Faces[1]));
        var (before, after) = NativeVolumes();
        var precision = 2e-10 * before + 1e-5;
        await Assert.That(body.GetVolume(1e-10)).IsEqualTo(before).Within(precision);
        await Assert.That(restored.GetVolume(1e-10)).IsEqualTo(after).Within(precision);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(body))).IsEqualTo(original);
    }

    [Test]
    [Arguments(2)]
    [Arguments(9)]
    public async Task A_mass_on_either_retired_vertex_should_refuse_the_edit_atomically(int index)
    {
        var native = await NativeShortRibConicalRimRoundTests.ReadArchivedBrep();
        var input = native with { Vertices = native.Vertices.SetItem(index, native.Vertices[index] with
            { MassAttribute = new MassAttributeRecord(2, .1) }) };
        var body = NativeShortRibConicalRimRoundTests.ReadStrict(input);
        var snapshot = JsonSerializer.Serialize(input);
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(ExactRoundBuilder.TryInsertOpenRound(body, new(14), .5, out var core, out _)).IsFalse();
        await Assert.That(core).IsNull();
        await Assert.That(BrepOperations.TryRoundSelectedEdgesWithRefusal(input, [new(new(14), .5)], out var portable,
            out var created, out _)).IsFalse();
        await Assert.That(portable).IsNull();
        await Assert.That(created.IsEmpty).IsTrue();
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(snapshot);
        await Assert.That(body.GetVertex(new(index)).MassAttribute.HasValue).IsTrue();
    }

    [Test]
    public async Task A_radius_past_the_end_of_the_shorter_cone_should_leave_the_source_available()
    {
        var native = await NativeShortRibConicalRimRoundTests.ReadArchivedBrep();
        var body = NativeShortRibConicalRimRoundTests.ReadStrict(native);
        var stock = JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(body));
        var ok = ExactRoundBuilder.TryInsertOpenRound(body, new(14), 6, out var rounded, out _);
        await Assert.That(ok).IsFalse();
        await Assert.That(rounded).IsNull();
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(body))).IsEqualTo(stock);
    }

    private static (double Before, double After) NativeVolumes()
    {
        const double angle = Math.PI / 15;
        var a = new Point3d(18, 28.5, 0);
        var b = new Point3d(26.743129, 33.353628, 0);
        var c = new Point3d(27.370857, 30.842714, 0);
        var frustum = Math.PI * 48 / 3 * (24 * 24 + 24 * 36 + 36 * 36);
        var triangle = Math.Abs(b.OffsetFrom(a).Cross(c.OffsetFrom(a)).Z) / 2;
        var rib = triangle * (a.Y + b.Y + c.Y) / 3 * angle;
        var root = CornerMoment(a, new(-1, -.25, 0), b.OffsetFrom(a), 1);
        var top = CornerMoment(b, a.OffsetFrom(b), c.OffsetFrom(b), .5);
        var before = frustum + rib + angle * root;
        return (before, before - angle * top);

        static double CornerMoment(Point3d corner, Vector3d first, Vector3d second, double radius)
        {
            var a = first.Divide(first.Length);
            var b = second.Divide(second.Length);
            var phi = Math.Acos(a.Dot(b));
            var t = radius / Math.Tan(phi / 2);
            var sum = a.Add(b);
            var y = sum.Y / sum.Length;
            var center = corner.Y + y * radius / Math.Sin(phi / 2);
            var kiteArea = radius * t;
            var kiteCentroid = (4 * corner.Y + (a.Y + b.Y) * t + 2 * center) / 6;
            var half = (Math.PI - phi) / 2;
            var sectorCentroid = center - y * 2 * radius * Math.Sin(half) / (3 * half);
            return kiteArea * kiteCentroid - radius * radius * half * sectorCentroid;
        }
    }
}
