// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/tests/blend.rs::a_setback_too_long_at_a_corner_is_refused_by_the_kernel (#3145).

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class TryRoundPlanarSetbackTests
{
    /// <summary>Reports the original corner and local limit, builds at that exact value, and refuses the next larger value.</summary>
    [Test]
    [Arguments(1e-5, 9.98999999999996)]
    [Arguments(1e-6, 9.99899999999996)]
    public async Task Should_report_the_inclusive_native_overlap_limit(double uprightZone, double expected)
    {
        const double height = 10;
        const double bodyZone = 1e-5;
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 30, 20, height);
        var corner = new BrepVertexId(Enumerable.Range(0, box.Vertices.Length).Single(index =>
            box.GetVertex(new(index)).Point == new Point3d(30, 0, height)));
        var upright = Pick(box, new(30, 0, 5));
        var rounds = new BrepEdgeRound[] { new(Pick(box, new(15, 0, height)), 1), new(Pick(box, new(30, 10, height)), 1), new(upright, 1) };
        var input = BrepConverter.ToRecordWithRadialUses(box) with { Tolerance = bodyZone };
        input = input with { Edges = input.Edges.SetItem(upright.Index, input.Edges[upright.Index] with { Tolerance = uprightZone }) };
        var before = JsonSerializer.Serialize(input);
        await Assert.That(input.Edges[upright.Index].IsRayTraversalReversed).IsTrue();

        var overlong = BrepOperations.TryRoundPlanarSetback(input, corner, rounds, 50, out var absent, out var refusal);
        await Assert.That(overlong).IsFalse();
        await Assert.That(absent).IsNull();
        var named = refusal ?? throw new InvalidOperationException("The certified corner must report its overlap limit.");
        await Assert.That(named.Vertex).IsEqualTo(corner);
        // The pinned line bracket for the upright debits 4.020799806523492e-14 from its exact 10-unit chord.
        await Assert.That(named.Largest).IsEqualTo(expected);
        await Assert.That(named.Largest).IsEqualTo(height - 1000 * uprightZone).Within(1e-12);

        foreach (var outside in new[] { Math.BitIncrement(named.Largest), named.Largest + 1e-9 })
        {
            var accepted = BrepOperations.TryRoundPlanarSetback(input, corner, rounds, outside, out absent, out refusal);
            await Assert.That(accepted).IsFalse();
            await Assert.That(absent).IsNull();
            await Assert.That(refusal).IsEqualTo((BrepSetbackTooLongRefusal?)named);
        }

        var atLimit = BrepOperations.TryRoundPlanarSetback(input, corner, rounds, named.Largest, out var record, out refusal);
        await Assert.That(atLimit).IsTrue();
        await Assert.That(refusal).IsNull();
        var output = record ?? throw new InvalidOperationException("The reported overlap limit must allow this stock to round.");
        output.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(output, validateTopology: true);
        var full = body.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(full.IsValid).IsTrue().Because(string.Join(" | ", full.Findings));
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((15, 36, 23));
        await Assert.That(body.GetVolume(1e-10)).IsLessThan(6000);
        var rim = body.Faces.ToArray().Single(face => face.SurfaceLabel is CylinderFaceLabel cylinder && cylinder.Radius == 1 &&
            Math.Abs(cylinder.Frame.ZAxis.Z) > 1 - 1e-12);
        var controls = rim.Surface.ControlPoints.ToArray();
        await Assert.That(controls.Max(point => point.Z) - controls.Min(point => point.Z)).IsEqualTo(height - named.Largest).Within(1e-12);

        var selected = rounds.Select(round => round.Edge.Index).ToHashSet();
        var originalTraversal = input.Edges.Select((edge, id) => (edge, id)).Where(item => !selected.Contains(item.id))
            .Select(item => item.edge.IsRayTraversalReversed).ToArray();
        await Assert.That(originalTraversal.Any(reversed => reversed)).IsTrue();
        await Assert.That(output.Edges.Take(originalTraversal.Length).Select(edge => edge.IsRayTraversalReversed)
            .SequenceEqual(originalTraversal)).IsTrue();

        var incomplete = BrepOperations.TryRoundPlanarSetback(input, corner, rounds.AsSpan(0, 2), 50, out absent, out refusal);
        await Assert.That(incomplete).IsFalse();
        await Assert.That(absent).IsNull();
        await Assert.That(refusal).IsNull();
        await Assert.That(() => BrepOperations.TryRoundPlanarSetback(input, corner, rounds, 50, out _, out _,
            cancellationToken: new CancellationToken(true))).Throws<OperationCanceledException>();
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(before);
    }

    /// <summary>Reports the six native setback faces in Kernel result order when marking is enabled.</summary>
    [Test]
    public async Task Should_mark_only_the_native_setback_patch_in_kernel_output()
    {
        var (source, corner, rounds) = ReadNativePatchStock();
        await Assert.That(ExactRoundBuilder.TryInsertPlanarSetback(source, corner, rounds, 8, out var marked,
            out var patchReport, markCornerPatches: true)).IsTrue();
        await Assert.That(ExactRoundBuilder.TryInsertPlanarSetback(source, corner, rounds, 8, out var withDefault,
            out var defaultReport)).IsTrue();
        await Assert.That(ExactRoundBuilder.TryInsertPlanarSetback(source, corner, rounds, 8, out var disabled,
            out var disabledReport, markCornerPatches: false)).IsTrue();

        await Assert.That(defaultReport).IsNull();
        await Assert.That(disabledReport).IsNull();
        var record = BrepConverter.ToRecordWithRadialUses(marked!);
        var serialized = JsonSerializer.Serialize(record);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(withDefault!))).IsEqualTo(serialized);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(disabled!))).IsEqualTo(serialized);
        await CheckNativePatchReport(record, corner, patchReport);
    }

    /// <summary>Publishes the same marked setback faces through Ops and keeps marking optional.</summary>
    [Test]
    public async Task Should_publish_the_native_setback_patch_report_with_portable_face_ids()
    {
        var (source, corner, rounds) = ReadNativePatchStock();
        var stock = BrepConverter.ToRecordWithRadialUses(source);
        await Assert.That(BrepOperations.TryRoundPlanarSetback(stock, corner, rounds, 8, out var marked, out var refusal,
            out var patchReport, markCornerPatches: true)).IsTrue();
        await Assert.That(refusal).IsNull();
        await Assert.That(BrepOperations.TryRoundPlanarSetback(stock, corner, rounds, 8, out var withDefault, out _,
            out var defaultReport)).IsTrue();
        await Assert.That(BrepOperations.TryRoundPlanarSetback(stock, corner, rounds, 8, out var disabled, out _,
            out var disabledReport, markCornerPatches: false)).IsTrue();

        await Assert.That(defaultReport).IsNull();
        await Assert.That(disabledReport).IsNull();
        var serialized = JsonSerializer.Serialize(marked);
        await Assert.That(JsonSerializer.Serialize(withDefault)).IsEqualTo(serialized);
        await Assert.That(JsonSerializer.Serialize(disabled)).IsEqualTo(serialized);
        var record = JsonSerializer.Deserialize<BrepRecord>(serialized)!;
        await CheckNativePatchReport(record, corner, patchReport);
    }

    /// <summary>Leaves both the shape and patch report empty when the selected setback is refused.</summary>
    [Test]
    public async Task Should_publish_no_patch_report_when_the_setback_is_refused()
    {
        var (source, corner, rounds) = ReadNativePatchStock();
        await Assert.That(ExactRoundBuilder.TryInsertPlanarSetback(source, corner, rounds.AsSpan(0, 2), 8,
            out var body, out var kernelReport, markCornerPatches: true)).IsFalse();
        await Assert.That(body).IsNull();
        await Assert.That(kernelReport).IsNull();

        var stock = BrepConverter.ToRecordWithRadialUses(source);
        await Assert.That(BrepOperations.TryRoundPlanarSetback(stock, corner, rounds, 60, out var record,
            out var refusal, out var portableReport, markCornerPatches: true)).IsFalse();
        await Assert.That(record).IsNull();
        await Assert.That(refusal).IsNotNull();
        await Assert.That(portableReport).IsNull();
    }

    private static (Brep Body, BrepVertexId Corner, BrepEdgeRound[] Rounds) ReadNativePatchStock()
    {
        // SolidCore issue_1439_mark_corner_patches.rs uses the far corner of this box.
        var body = BrepPrimitives.CreateBox(Frame3d.Identity, 60, 40, 20);
        var corner = new BrepVertexId(Enumerable.Range(0, body.Vertices.Length)
            .Single(i => body.GetVertex(new(i)).Point == new Point3d(60, 40, 20)));
        var rounds = Enumerable.Range(0, body.Edges.Length).Select(i => new BrepEdgeId(i))
            .Where(id => body.GetEdge(id).StartVertex == corner || body.GetEdge(id).EndVertex == corner)
            .Select(id => new BrepEdgeRound(id, 5)).ToArray();
        return (body, corner, rounds);
    }

    private static async Task CheckNativePatchReport(BrepRecord record, BrepVertexId corner, BrepSetbackPatchReport? report)
    {
        var marked = report ?? throw new InvalidOperationException("The native setback must report its fill faces.");
        await Assert.That(marked.SourceCorner).IsEqualTo(corner);
        await Assert.That(marked.PatchFaces.Select(face => face.Index).SequenceEqual(Enumerable.Range(6, 6))).IsTrue();
        var labels = marked.PatchFaces.Select(face => record.Faces[face.Index].SurfaceLabel)
            .OfType<SetbackCornerDefinitionRecord>();
        await Assert.That(labels.Select(label => label.PatchIndex).SequenceEqual(Enumerable.Range(0, 6))).IsTrue();

        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        var validation = body.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(validation.IsValid).IsTrue().Because(string.Join(" | ", validation.Findings));
        await Assert.That(body.CheckOutwardSolid().IsOutward).IsTrue();

        var marks = marked.PatchFaces.ToHashSet();
        var retainedVertices = new HashSet<BrepVertexId>();
        var patchVertices = new HashSet<BrepVertexId>();
        var rim = 0;
        var inner = 0;
        for (var index = 0; index < body.Edges.Length; index++)
        {
            var edge = body.GetEdge(new(index));
            var owners = body.GetRadialEdgeUses(new(index)).ToArray();
            var count = owners.Count(use => marks.Contains(use.Face));
            if (count == 1)
                rim++;
            if (count == 2)
                inner++;
            if (count < owners.Length)
            {
                retainedVertices.Add(edge.StartVertex!.Value);
                retainedVertices.Add(edge.EndVertex!.Value);
            }
            if (count > 0)
            {
                patchVertices.Add(edge.StartVertex!.Value);
                patchVertices.Add(edge.EndVertex!.Value);
            }
        }
        await Assert.That(rim).IsEqualTo(9);
        await Assert.That(patchVertices.Count - inner - rim + marked.PatchFaces.Length).IsEqualTo(1);
        await Assert.That((body.Faces.Length - marks.Count, body.Edges.Length - inner, retainedVertices.Count))
            .IsEqualTo((9, 27, 19));
    }

    private static BrepEdgeId Pick(Brep body, Point3d point) => new(Enumerable.Range(0, body.Edges.Length).Single(index =>
    {
        var edge = body.GetEdge(new(index));
        return edge.Curve.Evaluate(edge.Interval.Midpoint) == point;
    }));
}
