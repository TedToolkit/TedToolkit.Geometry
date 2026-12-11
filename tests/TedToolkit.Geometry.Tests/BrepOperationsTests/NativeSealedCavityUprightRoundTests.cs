// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays rounds_on_the_upright_edges_of_a_sealed_cavity_fill_its_corners in solidcore-ops/tests/blend.rs.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class NativeSealedCavityUprightRoundTests
{
    private const double Tolerance = 1e-8;
    private static readonly Point2d[] Corners = [new(-8, -6), new(8, -6), new(8, 6), new(-8, 6)];

    [Test]
    [Arguments(1, 21d, false)]
    [Arguments(4, 21d, true)]
    [Arguments(2, 21d, true)]
    [Arguments(3, 20.125, false)]
    public async Task Should_fill_only_the_selected_sealed_cavity_corners_and_keep_the_original_boundary(int count, double lid, bool reverse)
    {
        var (input, source, guides) = ReadCavity(lid);
        var beforeVolume = 40 * 40 * lid - 16 * 12 * 10;
        var unchanged = JsonSerializer.Serialize(input);
        await Assert.That(source.GetVolume(1e-9)).IsEqualTo(beforeVolume).Within(1e-9);
        await Assert.That(source.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(source.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(source.GetMaterialCensus()).IsEqualTo((1, 1));
        await Assert.That(guides.Select(edge => edge.Index).SequenceEqual([20, 23, 22, 21])).IsTrue();

        var picked = guides[..count];
        if (reverse)
            Array.Reverse(picked);
        Brep? kernel;
        IReadOnlyList<BrepFaceId> added;
        if (count == 1)
        {
            await Assert.That(ExactRoundBuilder.TryInsertOpenRound(source, picked[0], 2, out kernel, out var face, Tolerance)).IsTrue();
            added = [face];
        }
        else
        {
            await Assert.That(ExactRoundBuilder.TryInsertOpenRounds(source, picked, 2, out kernel, out added, Tolerance)).IsTrue();
        }

        var requests = Array.ConvertAll(picked, edge => new BrepEdgeRound(edge, 2));
        await Assert.That(BrepOperations.TryRoundSelectedEdgesWithRefusal(input, requests, out var portable, out var portableFaces,
            out var refusal)).IsTrue();
        await Assert.That(refusal).IsNull();
        await Assert.That(added.Select(face => face.Index).SequenceEqual(Enumerable.Range(12, count))).IsTrue();
        await Assert.That(portableFaces.SequenceEqual(added)).IsTrue();
        if (kernel is null || portable is null)
            throw new InvalidOperationException("The sealed cavity must round through both ordinary entry points.");
        var text = JsonSerializer.Serialize(portable);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(kernel))).IsEqualTo(text);
        var output = JsonSerializer.Deserialize<BrepRecord>(text) ?? throw new InvalidOperationException("The cavity must survive strict exchange.");
        var result = ReadStrict(output);
        await Assert.That((output.Faces.Length, output.Edges.Length, output.Vertices.Length, output.Loops.Length))
            .IsEqualTo((12 + count, 24 + 3 * count, 16 + 2 * count, 12 + count));
        await Assert.That(result.GetMaterialCensus()).IsEqualTo((1, 1));
        await Assert.That(result.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(result.CheckOutwardSolid().IsOutward).IsTrue();
        var volume = beforeVolume + count * (1 - Math.PI / 4) * 2 * 2 * 10;
        await Assert.That(Math.Abs(result.GetVolume(1e-9) - volume) / volume).IsLessThan(1e-9);

        for (var i = 0; i < Corners.Length; i++)
        {
            var corner = Corners[i];
            var query = new Point3d(corner.X - .2 * Math.Sign(corner.X), corner.Y - .2 * Math.Sign(corner.Y), 15);
            await Assert.That(IsVoid(source, query)).IsTrue();
            await Assert.That(IsVoid(result, query)).IsEqualTo(i >= count);
        }

        await Assert.That(IsVoid(result, new(0, 0, 15))).IsTrue();
        await Assert.That(IsVoid(result, new(0, 0, (20 + lid) / 2))).IsFalse();
        await Assert.That(IsVoid(result, new(0, 0, 5))).IsFalse();
        await Assert.That(IsVoid(result, new(30, 0, 10))).IsTrue();

        for (var i = 0; i < added.Count; i++)
        {
            var corner = Corners[Array.IndexOf(guides, picked[i])];
            var label = result.GetFace(added[i]).SurfaceLabel as CylinderFaceLabel ??
                throw new InvalidOperationException("Each selected corner must use its own cylindrical blend.");
            await Assert.That(label.Radius).IsEqualTo(2d);
            await Assert.That(label.Frame.Origin.X).IsEqualTo(corner.X - 2 * Math.Sign(corner.X)).Within(1e-12);
            await Assert.That(label.Frame.Origin.Y).IsEqualTo(corner.Y - 2 * Math.Sign(corner.Y)).Within(1e-12);
        }

        await Assert.That(JsonSerializer.Serialize(output.Regions)).IsEqualTo(JsonSerializer.Serialize(input.Regions));
        for (var i = 0; i < input.Faces.Length; i++)
            await Assert.That(JsonSerializer.Serialize(output.Faces[i])).IsEqualTo(JsonSerializer.Serialize(input.Faces[i]));
        for (var i = 0; i < 6; i++)
            await Assert.That(JsonSerializer.Serialize(output.Loops[i])).IsEqualTo(JsonSerializer.Serialize(input.Loops[i]));
        for (var i = 0; i < 8; i++)
            await Assert.That(JsonSerializer.Serialize(output.Vertices[i])).IsEqualTo(JsonSerializer.Serialize(input.Vertices[i]));

        var held = new List<int>();
        for (var i = 0; i < input.Edges.Length; i++)
        {
            if (picked.Contains(new(i)))
                continue;
            var original = input.Edges[i];
            var current = output.Edges[i];
            if (i < 12)
            {
                await Assert.That(JsonSerializer.Serialize(current)).IsEqualTo(JsonSerializer.Serialize(original));
                continue;
            }
            await Assert.That(JsonSerializer.Serialize(current.Curve)).IsEqualTo(JsonSerializer.Serialize(original.Curve));
            await Assert.That(current.IsRayTraversalReversed).IsEqualTo(original.IsRayTraversalReversed);
            var previous = original.Uses ?? throw new InvalidOperationException("The source cavity edge must have both chart owners.");
            var occurrences = current.Uses ?? throw new InvalidOperationException("Both chart owners must survive a held cavity edge.");
            var interval = new ParameterInterval(current.Start, current.End);
            if (current.Start != original.Start || current.End != original.End)
            {
                held.Add(i);
                await Assert.That(interval.IsContainedBy(new(original.Start, original.End))).IsTrue();
                await Assert.That(result.TryBoundEdgeTrimGap(new(i), Tolerance, out _)).IsTrue();
            }
            foreach (var oldUse in previous)
            {
                var match = occurrences.Single(use => use.Face == oldUse.Face && use.LoopIndex == oldUse.LoopIndex && use.IsUpper == oldUse.IsUpper);
                var oldTrim = ReadTrim(input, oldUse);
                var newTrim = ReadTrim(output, match);
                await Assert.That(JsonSerializer.Serialize(newTrim.ParameterCurve)).IsEqualTo(JsonSerializer.Serialize(oldTrim.ParameterCurve));
                if (current.Start != original.Start || current.End != original.End)
                    await Assert.That(newTrim.ParameterInterval).IsEqualTo((TrimIntervalRecord?)new TrimIntervalRecord(interval.Min, interval.Max));
            }
        }

        if (count == 1)
            await Assert.That(held.SequenceEqual([12, 15, 16, 19])).IsTrue();
        if (count == 4)
            await Assert.That(held.SequenceEqual(Enumerable.Range(12, 8))).IsTrue();
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(source))).IsEqualTo(unchanged);
    }

    [Test]
    [Arguments(1, 13d)]
    [Arguments(4, 6.25)]
    [Arguments(2, 8.25)]
    public async Task Should_refuse_a_round_past_the_cavity_wall_or_with_overlapping_footprints(int count, double radius)
    {
        var (record, body, guides) = ReadCavity(21);
        var unchanged = JsonSerializer.Serialize(record);
        BrepEdgeId[] selected = count == 2 ? [guides[0], guides[2]] : guides[..count];
        await Assert.That(ExactRoundBuilder.TryInsertOpenRounds(body, selected, radius, out var kernel, out var kernelFaces, Tolerance))
            .IsFalse();
        await Assert.That(kernel).IsNull();
        await Assert.That(kernelFaces.Count).IsEqualTo(0);
        await Assert.That(BrepOperations.TryRoundSelectedEdgesWithRefusal(record, Array.ConvertAll(selected, edge => new BrepEdgeRound(edge, radius)),
            out var portable, out var faces, out _)).IsFalse();
        await Assert.That(portable).IsNull();
        await Assert.That(faces.IsEmpty).IsTrue();
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(body))).IsEqualTo(unchanged);
    }

    private static bool IsVoid(Brep body, Point3d point)
    {
        var classification = body.ClassifyPoint(point, includeBoundary: false);
        return body.GetRegion(classification.Region ?? throw new InvalidOperationException("The native witness must classify in a region.")).IsVoid;
    }

    private static (BrepRecord Record, Brep Body, BrepEdgeId[] Guides) ReadCavity(double top)
    {
        var block = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(-20, -20, 0)), 40, 40, top);
        var cavity = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(-8, -6, 10)), 16, 12, 10);
        var record = BrepOperations.Boolean(BrepConverter.ToRecordWithRadialUses(block),
            BrepConverter.ToRecordWithRadialUses(cavity), BrepBooleanOperation.Difference);
        var portable = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(record)) ??
            throw new InvalidOperationException("The Boolean cavity stock must survive strict readback.");
        var body = ReadStrict(portable);
        var guides = Corners.Select(corner => body.ClosestEdgeTo(new(corner.X, corner.Y, 15))?.Edge ??
            throw new InvalidOperationException("The sealed cavity guide must remain selectable.")).ToArray();
        return (portable, body, guides);
    }

    private static Brep ReadStrict(BrepRecord record)
    {
        BrepConverter.ValidateRecord(record);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        return BrepConverter.ToKernel(record, validateTopology: true);
    }

    private static TrimRecord ReadTrim(BrepRecord record, EdgeUseReferenceRecord use) =>
        record.Loops[record.Faces[use.Face].Loops[use.LoopIndex]].Trims[use.TrimIndex];
}
