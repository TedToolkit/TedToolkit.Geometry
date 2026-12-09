// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the plate in solidcore/tests/round_past_its_wall_on_the_continued_wall.rs.

using System.IO.Compression;
using System.Security.Cryptography;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class SelectedPlanarWallRoundTests
{
    /// <summary>Clips the exact round to the rim of a consumed wall while preserving the other face charts.</summary>
    [Test]
    [Arguments(10d, false)]
    [Arguments(20d, false)]
    [Arguments(50d, true)]
    [Arguments(90d, false)]
    public async Task Should_round_a_plate_on_its_continued_wall(double radius, bool placed)
    {
        var frame = Placement(placed);
        var (input, edge, far, consumed) = MakePlate(frame);
        var original = JsonSerializer.Serialize(input);

        var success = BrepOperations.TryRoundSelectedEdges(input, [new(edge, radius)], out var output, out var made);
        await Assert.That(success).IsTrue();
        var record = output ?? throw new InvalidOperationException("The continued-wall round did not build.");
        record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(original);
        await Assert.That(made.Single()).IsEqualTo(consumed);
        await Assert.That((record.Faces[consumed.Index].SurfaceLabel as CylinderSurfaceRecord)?.Radius).IsEqualTo((double?)radius);
        await Assert.That(JsonSerializer.Serialize(record.Loops[input.Faces[far.Index].Loops[0]]))
            .IsEqualTo(JsonSerializer.Serialize(input.Loops[input.Faces[far.Index].Loops[0]]));
        for (var index = 0; index < input.Faces.Length; index++)
            if (index != consumed.Index)
                await Assert.That(JsonSerializer.Serialize(record.Faces[index])).IsEqualTo(JsonSerializer.Serialize(input.Faces[index]));
        for (var index = 0; index < input.Edges.Length; index++)
        {
            var old = input.Edges[index];
            var next = record.Edges[index];
            await Assert.That((next.Start, next.End, next.StartVertex, next.EndVertex))
                .IsEqualTo((old.Start, old.End, old.StartVertex, old.EndVertex));
            await Assert.That(JsonSerializer.Serialize(next.Uses)).IsEqualTo(JsonSerializer.Serialize(old.Uses));
        }
        var roundTrims = record.Loops[record.Faces[consumed.Index].Loops[0]].Trims;
        await Assert.That(roundTrims.All(trim => trim.ParameterCurve is SplineCurve2dRecord)).IsTrue();
        await Assert.That(record.Loops.SelectMany(loop => loop.Trims)
            .Count(trim => trim.ParameterCurve is HomogeneousSplineCurve2dRecord)).IsEqualTo(2);

        var solid = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(solid.IsManifoldSolid).IsTrue();
        await Assert.That(solid.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That(solid.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That((solid.Faces.Length, solid.Edges.Length, solid.Vertices.Length)).IsEqualTo((6, 12, 8));
        foreach (var id in Enumerable.Range(0, solid.Edges.Length))
            await Assert.That(solid.TryBoundEdgeTrimGap(new(id), 1e-8, out _)).IsTrue();

        const double height = 10;
        const double width = 100;
        const double length = 100;
        var vertical = radius - height;
        var span = Math.Sqrt(radius * radius - vertical * vertical);
        var bottom = radius - span;
        var arc = Math.Acos(vertical / radius);
        var integral = (span * vertical + radius * radius * Math.Asin(span / radius)) / 2;
        var section = length * height - (height * bottom + radius * span - integral);
        var expectedArea = 2 * section + width * (2 * length - radius - bottom + height + radius * arc);
        await Assert.That(solid.GetVolume(1e-11)).IsEqualTo(width * section).Within(1e-6);
        await Assert.That(solid.GetSurfaceArea(1e-11)).IsEqualTo(expectedArea).Within(1e-6);

        await Assert.That(solid.ClassifyPoint(frame.ToWorld(new Point3d(bottom, 50, 0))).Location).IsEqualTo(BrepPointLocation.Edge);
        await Assert.That(solid.ClassifyPoint(frame.ToWorld(new Point3d(radius, 50, height))).Location).IsEqualTo(BrepPointLocation.Edge);
        var sampleX = radius * (1 - Math.Sin(arc / 2));
        var sampleZ = height - radius * (1 - Math.Cos(arc / 2));
        var sample = solid.ClassifyPoint(frame.ToWorld(new Point3d(sampleX, 50, sampleZ)));
        await Assert.That(sample.Boundary?.Face).IsEqualTo((BrepFaceId?)consumed);
        var kept = solid.ClassifyPoint(frame.ToWorld(new Point3d(sampleX, 50, sampleZ - .025)), includeBoundary: false);
        var removed = solid.ClassifyPoint(frame.ToWorld(new Point3d(sampleX, 50, sampleZ + .025)), includeBoundary: false);
        await Assert.That(kept.Region is { Index: > 0 }).IsTrue();
        await Assert.That(removed.Region).IsEqualTo((BrepRegionId?)new BrepRegionId(0));
    }

    /// <summary>A smaller round retains the original wall and adds a separate cylindrical face.</summary>
    [Test]
    public async Task Should_keep_the_wall_when_the_round_is_smaller_than_its_height()
    {
        var (input, edge, _, wall) = MakePlate(Frame3d.Identity);
        await Assert.That(BrepOperations.TryRoundSelectedEdges(input, [new(edge, 5)], out var output, out var made)).IsTrue();
        var record = output ?? throw new InvalidOperationException("The ordinary small round did not build.");
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var solid = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(solid.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That((solid.Faces.Length, solid.Edges.Length, solid.Vertices.Length)).IsEqualTo((7, 15, 10));
        await Assert.That(made.Single() == wall).IsFalse();
        await Assert.That(record.Faces[wall.Index].SurfaceLabel).IsNull();
    }

    /// <summary>Consumes the archived ten-millimeter top and places the new rail just below its former boundary.</summary>
    [Test]
    public async Task Should_round_the_archived_5158_plate_just_past_its_top()
    {
        const string archive = "5158-fillet-round-just-past-a-10mm-face.bodies.json.gz";
        var bytes = await File.ReadAllBytesAsync(Path.Combine(AppContext.BaseDirectory, "Reference", archive));
        await Assert.That(System.Convert.ToHexString(SHA256.HashData(bytes)))
            .IsEqualTo("F46E59E8F58FFDE11E861A6318C36D94BC1B56F8FBD6284F24AB1180B8D4CC27");
        using var memory = new MemoryStream(bytes);
        using var gzip = new GZipStream(memory, CompressionMode.Decompress);
        using var document = await JsonDocument.ParseAsync(gzip);
        var input = BrepConverter.FromSolidCoreRecord(document.RootElement.GetProperty("b2"));
        input.ValidateTopology(requireMatchingTrimParameters: true);
        var before = JsonSerializer.Serialize(input);
        var stock = BrepConverter.ToKernel(input, validateTopology: true);
        var selected = new BrepEdgeId(1);
        var guide = stock.GetEdge(selected);
        await Assert.That(guide.Curve.Evaluate(guide.Interval.Min)).IsEqualTo(new Point3d(0, 0, 20));
        await Assert.That(guide.Curve.Evaluate(guide.Interval.Max)).IsEqualTo(new Point3d(40, 0, 20));
        await Assert.That(stock.GetRadialEdgeUses(selected).ToArray().Select(use => use.Face.Index).SequenceEqual([0, 3])).IsTrue();
        await Assert.That(stock.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();

        const double radius = 10.01;
        await Assert.That(BrepOperations.TryRoundSelectedEdges(input, [new(selected, radius)], out var result, out var faces)).IsTrue();
        var record = result ?? throw new InvalidOperationException("The archived near-wall round did not build.");
        record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(before);
        await Assert.That(faces.Single()).IsEqualTo(new BrepFaceId(0));
        await Assert.That((record.Faces[0].SurfaceLabel as CylinderSurfaceRecord)?.Radius).IsEqualTo((double?)radius);
        for (var index = 1; index < input.Faces.Length; index++)
            await Assert.That(JsonSerializer.Serialize(record.Faces[index])).IsEqualTo(JsonSerializer.Serialize(input.Faces[index]));
        for (var index = 0; index < input.Edges.Length; index++)
            await Assert.That(JsonSerializer.Serialize(record.Edges[index].Uses)).IsEqualTo(JsonSerializer.Serialize(input.Edges[index].Uses));

        var solid = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(solid.IsManifoldSolid).IsTrue();
        await Assert.That(solid.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((solid.Faces.Length, solid.Edges.Length, solid.Vertices.Length)).IsEqualTo((6, 12, 8));
        await Assert.That(solid.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        foreach (var index in Enumerable.Range(0, solid.Edges.Length))
            await Assert.That(solid.TryBoundEdgeTrimGap(new(index), 1e-8, out _)).IsTrue();

        // The pin's rig grades the continued circle's exact section analytically.
        await Assert.That(solid.GetVolume(1e-11)).IsEqualTo(7139.874981155627).Within(1e-6);
        await Assert.That(solid.GetSurfaceArea(1e-11)).IsEqualTo(2585.1403984396748).Within(1e-6);
        var front = solid.GetEdge(selected);
        var back = solid.GetEdge(new(3));
        var frontMid = front.Curve.Evaluate(front.Interval.Midpoint);
        var backMid = back.Curve.Evaluate(back.Interval.Midpoint);
        await Assert.That(frontMid.OffsetFrom(new Point3d(20, 0, 9.99)).Length).IsLessThanOrEqualTo(1e-10);
        await Assert.That(backMid.OffsetFrom(new Point3d(20, 10, 19.999995004993757)).Length).IsLessThanOrEqualTo(1e-10);
    }

    private static Frame3d Placement(bool placed)
    {
        if (!placed)
            return Frame3d.Identity;
        return Frame3d.TryCreate(new(13, -17, 23), new(0, 1, 0), new(0, 0, 1), out var frame) ? frame :
            throw new InvalidOperationException("The fixture placement is invalid.");
    }

    private static (BrepRecord Body, BrepEdgeId Edge, BrepFaceId Far, BrepFaceId Wall) MakePlate(Frame3d frame)
    {
        var stock = BrepPrimitives.CreateBox(frame, 100, 100, 10);
        var record = BrepConverter.ToRecordWithRadialUses(stock);
        var edge = new BrepEdgeId(Enumerable.Range(0, stock.Edges.Length).Single(index =>
        {
            var item = stock.GetEdge(new(index));
            return frame.ToLocal(item.Curve.Evaluate(item.Interval.Midpoint)) == new Point3d(0, 50, 10);
        }));
        var far = WallAt(100);
        var retained = record.Faces[far.Index] with { MassAttribute = new MassAttributeRecord(.01, .2) };
        return (record with { Faces = record.Faces.SetItem(far.Index, retained) }, edge, far, WallAt(0));

        BrepFaceId WallAt(double x) => new(Enumerable.Range(0, stock.Faces.Length).Single(index =>
            stock.GetFace(new(index)).Surface.ControlPoints.ToArray().All(point => frame.ToLocal(point).X == x)));
    }
}
