// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Ports the #13704 bend specimen in solidcore-ops/src/offset/tests.rs.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class BentSheetThickeningTests
{
    /// <summary>Builds an outward solid with both concentric bends and the native quarter-annulus volume.</summary>
    [Test]
    [Arguments(-1d)]
    [Arguments(-1.9d)]
    [Arguments(1d)]
    [Arguments(3d)]
    public async Task Should_thicken_both_sides_of_the_cylindrical_bend(double thickness)
    {
        var (record, stock, _, circle) = CreateBentSheet();
        var source = JsonSerializer.Serialize(record);
        var thickened = BrepOperations.ThickenSheet(record, thickness);
        thickened.ValidateTopology(requireMatchingTrimParameters: true);
        var result = BrepConverter.ToKernel(thickened, validateTopology: true);
        await Assert.That(JsonSerializer.Serialize(record)).IsEqualTo(source);
        await Assert.That(result.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(result.CheckOutwardSolid().IsOutward).IsTrue();
        await Assert.That(result.GetMaterialCensus()).IsEqualTo((1, 0));
        var offsetRadius = 2 + thickness;
        var section = 20 * Math.Abs(thickness) + Math.PI / 4 * Math.Abs(offsetRadius * offsetRadius - 4);
        await Assert.That(result.GetVolume(1e-9)).IsEqualTo(8 * section).Within(1e-6);
        var perimeter = 40 + Math.PI / 2 * (2 + offsetRadius) + 2 * Math.Abs(thickness);
        await Assert.That(result.GetSurfaceArea(1e-9)).IsEqualTo(2 * section + 8 * perimeter).Within(1e-6);

        var faces = result.Faces.ToArray();
        foreach (var radius in new[] { 2, offsetRadius })
        {
            var support = new CylinderSurface3d(circle, radius);
            await Assert.That(faces.Count(face => face.Surface.LiesOnAnalyticSupport(support))).IsEqualTo(1);
        }
        var vertices = result.Vertices.ToArray();
        foreach (var vertex in stock.Vertices.ToArray())
            await Assert.That(vertices.Count(candidate => candidate.Point.OffsetFrom(vertex.Point).Length < 1e-9)).IsEqualTo(1);
    }

    /// <summary>Reports corresponding skins, edge copies and coalesced walls for one-sided and symmetric bends.</summary>
    [Test]
    [Arguments(-1d, false)]
    [Arguments(1d, false)]
    [Arguments(-3d, true)]
    [Arguments(3d, true)]
    public async Task Should_report_both_bend_skins_and_their_wall_origins(double thickness, bool symmetric)
    {
        var (record, _, _, circle) = CreateBentSheet();
        var source = record.CreateCanonicalPart().Record;
        var saved = JsonSerializer.Serialize(source);
        var original = BrepConverter.ToKernel(source, validateTopology: true);
        var tracked = BrepOperations.ThickenSheetWithHistory(source, thickness, symmetric);
        var body = BrepConverter.ToKernel(tracked.Body, validateTopology: true);
        tracked.Body.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((10, 24, 16));
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(body.CheckOutwardSolid().IsOutward).IsTrue();
        var a = symmetric ? 2 - .5 * thickness : 2;
        var b = symmetric ? 2 + .5 * thickness : 2 + thickness;
        var section = 20 * Math.Abs(thickness) + Math.PI / 4 * Math.Abs(b * b - a * a);
        await Assert.That(body.GetVolume(1e-9)).IsEqualTo(8 * section).Within(1e-6);
        foreach (var radius in new[] { a, b })
        {
            var support = new CylinderSurface3d(circle, radius);
            await Assert.That(body.Faces.ToArray().Count(face => face.Surface.LiesOnAnalyticSupport(support))).IsEqualTo(1);
        }

        await CheckBendHistory(original, body, tracked, symmetric);
        var ordinary = BrepOperations.ThickenSheet(source, thickness, symmetric);
        await Assert.That(JsonSerializer.Serialize(tracked.Body)).IsEqualTo(JsonSerializer.Serialize(ordinary));
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(saved);
    }

    /// <summary>Reports the source bend, requested thickness and radius when inward thickening collapses the bend.</summary>
    [Test]
    [Arguments(-1.99999995d)]
    [Arguments(-2d)]
    [Arguments(-2.5d)]
    [Arguments(-3d)]
    public async Task Should_report_the_source_bend_when_its_radius_collapses(double thickness)
    {
        var (record, _, bend, _) = CreateBentSheet();
        var source = JsonSerializer.Serialize(record);
        var error = await Assert.That(() => BrepOperations.ThickenSheet(record, thickness))
            .Throws<BrepOffsetRadiusCollapseException>();
        await Assert.That(error?.Face).IsEqualTo(bend);
        await Assert.That(error?.Distance).IsEqualTo(thickness);
        await Assert.That(error?.Radius is double radius && Math.Abs(radius - 2) <= 1e-9).IsTrue();
        await Assert.That(JsonSerializer.Serialize(record)).IsEqualTo(source);
    }

    /// <summary>Reports the intermediate radius when the inward second stage of a symmetric thickening collapses the bend.</summary>
    [Test]
    [Arguments(-4d, 4d)]
    [Arguments(-4.5d, 4.25d)]
    public async Task Should_report_the_first_offset_radius_when_the_second_symmetric_stage_collapses(double thickness, double radius)
    {
        var (record, _, bend, _) = CreateBentSheet();
        var source = JsonSerializer.Serialize(record);
        var error = await Assert.That(() => BrepOperations.ThickenSheet(record, thickness, symmetric: true))
            .Throws<BrepOffsetRadiusCollapseException>();
        await Assert.That(error?.Face).IsEqualTo(bend);
        await Assert.That(error?.Distance).IsEqualTo(thickness);
        await Assert.That(error?.Radius is double measured && Math.Abs(measured - radius) <= 1e-9).IsTrue();
        await Assert.That(JsonSerializer.Serialize(record)).IsEqualTo(source);
    }

    private static async Task CheckBendHistory(Brep original, Brep body, BrepHistoryResult tracked, bool symmetric)
    {
        var history = tracked.History;
        history.ValidateCounts(new(body.Faces.Length, body.Edges.Length), [new(original.Faces.Length, original.Edges.Length)]);
        var edgeTags = history.Edges.SelectMany(edge => edge.Origins).OfType<BrepHistoryEdgeOrigin.Edge>().ToArray();
        await Assert.That(history.Edges.Count(edge => edge.Origins.IsEmpty)).IsEqualTo(4);
        await Assert.That(history.Edges.All(edge => edge.Origins.Length <= 1)).IsTrue();
        for (var i = 0; i < original.Edges.Length; i++)
            await Assert.That(edgeTags.Count(origin => origin == new BrepHistoryEdgeOrigin.Edge(0, i))).IsEqualTo(2);

        var walls = new List<int>();
        for (var i = 0; i < history.Faces.Length; i++)
        {
            var entry = history.Faces[i];
            var edges = body.GetFaceEdgeIds(new(i)).SelectMany(id => history.Edges[id.Index].Origins)
                .OfType<BrepHistoryEdgeOrigin.Edge>().Select(origin => origin.EdgeIndex).Distinct().ToHashSet();
            if (entry.Origins is [{ Kind: BrepHistoryFaceOriginKind.Face or BrepHistoryFaceOriginKind.Offset } skin])
            {
                await Assert.That(body.GetFace(new(i)).Plane is null).IsTrue();
                var originalEdges = original.GetFaceEdgeIds(new(skin.Index));
                await Assert.That(edges.SetEquals(originalEdges.Select(id => id.Index))).IsTrue();
                continue;
            }

            await Assert.That(entry.Change).IsEqualTo(BrepHistoryChange.Generated);
            await Assert.That(body.GetFace(new(i)).Plane is not null && tracked.Body.Faces[i].Plane is not null).IsTrue();
            await Assert.That(edges.All(id => original.GetRadialEdgeUses(new(id)).Length == 1)).IsTrue();
            walls.Add(edges.Count);
            if (edges.Count == 1)
                await Assert.That(entry.Origins.Single()).IsEqualTo(BrepHistoryFaceOrigin.Edge(0, edges.Single()));
            else
                await Assert.That(entry.Origins.IsEmpty).IsTrue();
        }
        await Assert.That(walls.Order().SequenceEqual([1, 1, 3, 3])).IsTrue();

        for (var i = 0; i < original.Faces.Length; i++)
        {
            var retained = BrepHistoryFaceOrigin.Face(0, i);
            var offset = BrepHistoryFaceOrigin.Offset(0, i);
            await Assert.That(history.Faces.Count(face => face.Change == BrepHistoryChange.Kept &&
                face.Origins is [var origin] && origin == retained)).IsEqualTo(symmetric ? 0 : 1);
            await Assert.That(history.Faces.Count(face => face.Change == BrepHistoryChange.Generated &&
                face.Origins is [var origin] && origin == offset)).IsEqualTo(symmetric ? 2 : 1);
        }
    }

    private static (BrepRecord Record, Brep Stock, BrepFaceId Bend, Frame3d Circle) CreateBentSheet()
    {
        if (!Frame3d.TryCreate(new(0, 0, 2), new(1, 0, 0), new(0, 0, -1), out var section))
            throw new InvalidOperationException("The native bend section frame cannot be represented.");
        ICurve3d[] profile =
        [
            new LineSegment3d(new(2, 0, 12), new(2, 0, 2)),
            new CircularArc3d(new(section, 2), 0, Math.PI / 2),
            new LineSegment3d(default, new(-10, 0, 0)),
        ];
        var open = BrepPrimitives.CreateExtrusion(profile, new(0, 1, 0), 8, capEnds: false);
        var record = BrepConverter.ToRecordWithRadialUses(open);
        var source = BrepConverter.ToKernel(record, validateTopology: true);
        var expected = new CylinderSurface3d(section, 2);
        var bend = new BrepFaceId(Enumerable.Range(0, source.Faces.Length).Single(i => source.GetFace(new(i)).Surface.LiesOnAnalyticSupport(expected)));
        return (record, source, bend, section);
    }
}
