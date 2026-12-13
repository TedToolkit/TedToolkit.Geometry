// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays blend.rs::post_foot_blends_at_a_triangular_opening.

using System.Collections.Immutable;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class PostFootTriangularOpeningTests
{
    [Test]
    [Arguments(true, false)]
    [Arguments(true, true)]
    [Arguments(false, false)]
    [Arguments(false, true)]
    public async Task Should_keep_the_original_diagonal_wall_and_open_aperture(bool round, bool reverse)
    {
        var input = CreateStock(5);
        var source = ReadStrict(input);
        await Assert.That(source.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(source.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(source.GetVolume(1e-9)).IsEqualTo(12950d).Within(2e-8);
        var snapshot = JsonSerializer.Serialize(input);
        var selected = Select(source, reverse);
        var stockDiagonal = Enumerable.Range(0, source.Faces.Length).Select(i => new BrepFaceId(i)).Single(id =>
            source.GetFace(id).Plane is { Normal: var normal } && normal is { X: not 0, Y: not 0, Z: 0 });
        var originalDiagonal = input.Faces[stockDiagonal.Index];

        const double size = 4.2;
        var accepted = Apply(input, selected, round, size, out var result, out var faces);
        await Assert.That(accepted).IsTrue();
        var strict = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(result)) ??
            throw new InvalidOperationException("The original triangular stock must receive both blends.");
        var made = ReadStrict(strict);
        await Assert.That(made.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(made.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(made.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((made.Faces.Length, made.Edges.Length, made.Vertices.Length, made.Loops.Length)).IsEqualTo((14, 37, 24, 15));
        await Assert.That(faces.SequenceEqual([new BrepFaceId(source.Faces.Length), new BrepFaceId(source.Faces.Length + 1)])).IsTrue();
        var section = round ? 1 - Math.PI / 4 : .5;
        await Assert.That(made.GetVolume(1e-9)).IsEqualTo(12950 + 20 * size * size * section).Within(3e-6);
        var aperture = made.ClassifyPoint(new(11, 11, 2));
        await Assert.That(aperture.Region is { } outside && made.GetRegion(outside).IsExterior).IsTrue();
        var fill = made.ClassifyPoint(new(10.25, 5, 4.25));
        await Assert.That(fill.Region is { } inside && !made.GetRegion(inside).IsVoid).IsTrue();
        await Assert.That(JsonSerializer.Serialize(strict.Faces[stockDiagonal.Index])).IsEqualTo(JsonSerializer.Serialize(originalDiagonal));
        foreach (var loop in originalDiagonal.Loops)
            await Assert.That(JsonSerializer.Serialize(strict.Loops[loop])).IsEqualTo(JsonSerializer.Serialize(input.Loops[loop]));
        foreach (var id in source.GetFaceEdgeIds(stockDiagonal).ToArray())
        {
            var held = strict.Edges[id.Index];
            var original = input.Edges[id.Index];
            await Assert.That(JsonSerializer.Serialize(held.Curve)).IsEqualTo(JsonSerializer.Serialize(original.Curve));
            await Assert.That((held.StartVertex, held.EndVertex, held.Start, held.End, held.IsRayTraversalReversed, held.Tolerance))
                .IsEqualTo((original.StartVertex, original.EndVertex, original.Start, original.End, original.IsRayTraversalReversed, original.Tolerance));
            await Assert.That(made.TryBoundEdgeTrimGap(id, 5e-7, out _)).IsTrue();
        }
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(snapshot);
    }

    [Test]
    [Arguments(true)]
    [Arguments(false)]
    public async Task Should_refuse_the_same_size_when_the_actual_diagonal_bounds_a_narrower_opening(bool round)
    {
        var input = CreateStock(4);
        var source = ReadStrict(input);
        await Assert.That(source.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(source.GetVolume(1e-9)).IsEqualTo(12968d).Within(2e-8);
        var snapshot = JsonSerializer.Serialize(input);
        var selected = Select(source, false);
        await Assert.That(Apply(input, selected, round, 4.2, out var refused, out var absent)).IsFalse();
        await Assert.That(refused).IsNull();
        await Assert.That(absent.IsEmpty).IsTrue();
        await Assert.That(Apply(input, selected, round, 2, out var accepted, out var faces)).IsTrue();
        var result = ReadStrict(accepted ?? throw new InvalidOperationException("The smaller section clears this original opening."));
        await Assert.That(faces.Length).IsEqualTo(2);
        await Assert.That(result.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(result.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(snapshot);
    }

    [Test]
    [Arguments(true)]
    [Arguments(false)]
    public async Task Should_refuse_a_shifted_authored_floor_trim_on_the_original_guide(bool round)
    {
        var original = CreateStock(5);
        var source = ReadStrict(original);
        var selected = Select(source, false);
        var use = source.GetRadialEdgeUses(selected[0]).ToArray().Single(side =>
            source.GetFace(side.Face).Plane is { Origin.Z: 4, Normal.Z: 1 });
        var loopId = original.Faces[use.Face.Index].Loops[use.LoopIndex];
        var loop = original.Loops[loopId];
        var trim = loop.Trims[use.TrimIndex];
        var line = trim.ParameterCurve as SegmentRecord ?? throw new InvalidOperationException("Expected the original affine floor trim.");
        var moved = line with
        {
            Start = line.Start with { X = Math.BitIncrement(line.Start.X) },
            End = line.End with { X = Math.BitIncrement(line.End.X) },
        };
        var input = original with { Loops = original.Loops.SetItem(loopId, loop with
        {
            Trims = loop.Trims.SetItem(use.TrimIndex, trim with { ParameterCurve = moved }),
        }) };
        var shifted = ReadStrict(input);
        await Assert.That(shifted.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(shifted.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(JsonSerializer.Serialize(input.Edges)).IsEqualTo(JsonSerializer.Serialize(original.Edges));
        var snapshot = JsonSerializer.Serialize(input);
        await Assert.That(Apply(input, selected, round, 4.2, out var refused, out var absent)).IsFalse();
        await Assert.That(refused).IsNull();
        await Assert.That(absent.IsEmpty).IsTrue();
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(snapshot);
    }

    private static bool Apply(BrepRecord input, BrepEdgeId[] selected, bool round, double size,
        out BrepRecord? result, out ImmutableArray<BrepFaceId> faces) => round
        ? BrepOperations.TryRoundSelectedEdges(input, [new(selected[0], size), new(selected[1], size)], out result, out faces)
        : BrepOperations.TryBlendRunOut(input, selected, BrepBlendRunOutKind.Chamfer, [size, size], out result, out faces);

    private static BrepRecord CreateStock(double width)
    {
        static Brep Box(Vector3d origin, double x, double y, double z) => BrepPrimitives.CreateBox(Frame3d.Identity.Translate(origin), x, y, z);
        var host = Brep.Boolean(Box(default, 50, 50, 4), Box(new(0, 0, 4), 10, 10, 30), BrepBooleanOperation.Union);
        Point2d a = new(10, 10), b = new(10 + width, 10), c = new(10, 10 + width);
        var triangle = new PlanarProfileLoop([new ProfileLine(a, b), new ProfileLine(b, c), new ProfileLine(c, a)]);
        var cutter = BrepPrimitives.CreateProfilePrism(new(triangle), Frame3d.Identity, -1, 5);
        return BrepConverter.ToRecordWithRadialUses(Brep.Boolean(host, cutter, BrepBooleanOperation.Difference));
    }

    private static Brep ReadStrict(BrepRecord input)
    {
        input.ValidateTopology(requireMatchingTrimParameters: true);
        return BrepConverter.ToKernel(input, validateTopology: true);
    }

    private static BrepEdgeId[] Select(Brep source, bool reverse)
    {
        var a = source.ClosestEdgeTo(new(10, 5, 4))?.Edge ?? throw new InvalidOperationException("The first original guide is missing.");
        var b = source.ClosestEdgeTo(new(5, 10, 4))?.Edge ?? throw new InvalidOperationException("The second original guide is missing.");
        return reverse ? [b, a] : [a, b];
    }
}
