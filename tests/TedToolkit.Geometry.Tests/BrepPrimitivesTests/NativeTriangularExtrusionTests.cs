// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the raw line-profile precursor in blend.rs::post_foot_blends_at_a_triangular_opening.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed class NativeTriangularExtrusionTests
{
    [Test]
    [Arguments(true, false)]
    [Arguments(true, true)]
    [Arguments(false, false)]
    [Arguments(false, true)]
    public async Task Should_keep_the_raw_triangle_walls_analytically_bound_through_difference_and_separate_ends(bool round, bool reverse)
    {
        var lines = Triangle();
        var direction = new Vector3d(0, 0, 1);
        var raw = BrepPrimitives.CreateExtrusion(lines.Cast<ICurve3d>().ToArray(), direction, 6);
        var previousForm = BrepPrimitives.CreateLinearSweep(lines.Select(line => line.ToBSplineCurve()).ToArray(), direction, 6);
        await CheckSolid(raw);
        await Assert.That((raw.Faces.Length, raw.Edges.Length, raw.Vertices.Length, raw.Loops.Length)).IsEqualTo((5, 9, 6, 5));
        await Assert.That(raw.GetVolume(1e-9)).IsEqualTo(75d).Within(3e-9);
        await Assert.That(raw.Faces.ToArray().Count(face => face.Plane is not null)).IsEqualTo(3);
        for (var i = 0; i < raw.Faces.Length; i++)
        {
            var id = new BrepFaceId(i);
            var before = previousForm.GetFace(id);
            var after = raw.GetFace(id);
            await Assert.That(after.Surface.ActiveSurfaceBounds).IsEqualTo(before.Surface.ActiveSurfaceBounds);
            await Assert.That(after.Surface.ControlPoints.SequenceEqual(before.Surface.ControlPoints)).IsTrue();
        }
        var formerTool = BrepConverter.ToRecordWithRadialUses(previousForm);
        var currentTool = BrepConverter.ToRecordWithRadialUses(raw);
        for (var i = 0; i < raw.Edges.Length; i++)
        {
            var before = formerTool.Edges[i];
            var after = currentTool.Edges[i];
            await Assert.That((after.Start, after.End, after.StartVertex, after.EndVertex, after.Tolerance, after.IsRayTraversalReversed))
                .IsEqualTo((before.Start, before.End, before.StartVertex, before.EndVertex, before.Tolerance, before.IsRayTraversalReversed));
            await Assert.That(JsonSerializer.Serialize(after.Curve)).IsEqualTo(JsonSerializer.Serialize(before.Curve));
        }

        static Brep Box(Vector3d origin, double x, double y, double z) =>
            BrepPrimitives.CreateBox(Frame3d.Identity.Translate(origin), x, y, z);
        var original = Brep.Boolean(Box(default, 50, 50, 4), Box(new(0, 0, 4), 10, 10, 30), BrepBooleanOperation.Union);
        var cut = Brep.Boolean(original, raw, BrepBooleanOperation.Difference);
        var input = BrepConverter.ToRecordWithRadialUses(cut);
        var stock = ReadStrict(input);
        await CheckSolid(stock);
        await Assert.That((stock.Faces.Length, stock.Edges.Length, stock.Vertices.Length, stock.Loops.Length)).IsEqualTo((12, 31, 20, 13));
        await Assert.That(stock.GetVolume(1e-9)).IsEqualTo(12950d).Within(3e-9);
        var snapshot = JsonSerializer.Serialize(input);
        var a = Pick(stock, new(10, 5, 4));
        var b = Pick(stock, new(5, 10, 4));
        BrepEdgeId[] guides = reverse ? [b, a] : [a, b];
        var diagonal = Enumerable.Range(0, stock.Faces.Length).Select(i => new BrepFaceId(i)).Single(id =>
            stock.GetFace(id).Plane is { Normal: { X: not 0, Y: not 0, Z: 0 } });

        const double size = 4.2;
        var accepted = round
            ? BrepOperations.TryRoundSelectedEdges(input, [new(guides[0], size), new(guides[1], size)], out var result, out var made)
            : BrepOperations.TryBlendRunOut(input, guides, BrepBlendRunOutKind.Chamfer, [size, size], out result, out made);
        await Assert.That(accepted).IsTrue();
        await Assert.That(made.SequenceEqual([new BrepFaceId(12), new BrepFaceId(13)])).IsTrue();
        var exchange = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(result)) ??
            throw new InvalidOperationException("The native line-profile predecessor must take the same two separate ends.");
        var finished = ReadStrict(exchange);
        await CheckSolid(finished);
        await Assert.That((finished.Faces.Length, finished.Edges.Length, finished.Vertices.Length, finished.Loops.Length)).IsEqualTo((14, 37, 24, 15));
        var section = round ? 1 - Math.PI / 4 : .5;
        await Assert.That(finished.GetVolume(1e-9)).IsEqualTo(12950 + 20 * section * size * size).Within(3e-6);
        var aperture = finished.ClassifyPoint(new(11, 11, 2));
        await Assert.That(aperture.Region is { } outside && finished.GetRegion(outside).IsExterior).IsTrue();
        await Assert.That(JsonSerializer.Serialize(exchange.Faces[diagonal.Index])).IsEqualTo(JsonSerializer.Serialize(input.Faces[diagonal.Index]));
        foreach (var loop in input.Faces[diagonal.Index].Loops)
            await Assert.That(JsonSerializer.Serialize(exchange.Loops[loop])).IsEqualTo(JsonSerializer.Serialize(input.Loops[loop]));
        foreach (var edge in stock.GetFaceEdgeIds(diagonal))
        {
            var prior = input.Edges[edge.Index];
            var held = exchange.Edges[edge.Index];
            await Assert.That((held.Start, held.End, held.StartVertex, held.EndVertex, held.Tolerance, held.IsRayTraversalReversed))
                .IsEqualTo((prior.Start, prior.End, prior.StartVertex, prior.EndVertex, prior.Tolerance, prior.IsRayTraversalReversed));
            await Assert.That(JsonSerializer.Serialize(held.Curve)).IsEqualTo(JsonSerializer.Serialize(prior.Curve));
        }
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(snapshot);
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_keep_the_existing_open_triangle_and_capped_four_sided_sweep_charts(bool square)
    {
        var lines = square ? Square() : Triangle();
        var direction = new Vector3d(0, 0, 1);
        var expected = BrepPrimitives.CreateLinearSweep(lines.Select(line => line.ToBSplineCurve()).ToArray(),
            direction, 6, capEnds: square);
        var made = BrepPrimitives.CreateExtrusion(lines.Cast<ICurve3d>().ToArray(), direction, 6, capEnds: square);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(made)))
            .IsEqualTo(JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(expected)));
    }

    private static LineSegment3d[] Triangle()
    {
        Point3d a = new(10, 10, -1), b = new(15, 10, -1), c = new(10, 15, -1);
        return [new(a, b), new(b, c), new(c, a)];
    }

    private static LineSegment3d[] Square()
    {
        Point3d a = new(10, 10, -1), b = new(15, 10, -1), c = new(15, 15, -1), d = new(10, 15, -1);
        return [new(a, b), new(b, c), new(c, d), new(d, a)];
    }

    private static Brep ReadStrict(BrepRecord record)
    {
        BrepConverter.ValidateRecord(record);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        return BrepConverter.ToKernel(record, validateTopology: true);
    }

    private static async Task CheckSolid(Brep body)
    {
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.CheckOutwardSolid().IsOutward).IsTrue();
    }

    private static BrepEdgeId Pick(Brep body, Point3d at) => body.ClosestEdgeTo(at)?.Edge ??
        throw new InvalidOperationException("The original through-cut guide must remain selectable.");
}
