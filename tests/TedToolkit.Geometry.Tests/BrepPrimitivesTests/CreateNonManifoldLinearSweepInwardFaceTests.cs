// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.Text.Json;
using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed class CreateNonManifoldLinearSweepInwardFaceTests
{
    /// <summary>Refuses a signed translation into the selected bottom face before building a swept cell.</summary>
    [Test]
    [Arguments(0d, 1d, 5d, BrepSweepJoin.Stitch)]
    [Arguments(0d, 3d, 5d, BrepSweepJoin.Stitch)]
    [Arguments(0d, -1d, -5d, BrepSweepJoin.Stitch)]
    [Arguments(0d, 1d, 5d, BrepSweepJoin.Piecewise)]
    [Arguments(1d, 1d, 5d, BrepSweepJoin.Stitch)]
    [Arguments(0d, 1d, 5d, BrepSweepJoin.Separate)]
    public async Task Should_refuse_an_exterior_planar_face_swept_into_the_box(double x, double z, double distance, BrepSweepJoin join)
    {
        var source = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 10);
        var input = Snapshot(source);
        var selection = new BrepSweepSelection(source, faces: [ReadHorizontalFace(source, 0)]);
        await Assert.That(() => BrepPrimitives.CreateNonManifoldLinearSweep(source, selection, new(x, 0, z), distance, join))
            .Throws<ArgumentException>();
        await Assert.That(Snapshot(source)).IsEqualTo(input);
    }

    /// <summary>Rejects the whole selection when a later exterior face travels inward.</summary>
    [Test]
    public async Task Should_refuse_a_mixed_selection_with_an_inward_face()
    {
        var source = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 10);
        var input = Snapshot(source);
        var selection = new BrepSweepSelection(source, faces: [ReadHorizontalFace(source, 10), ReadHorizontalFace(source, 0)]);
        await Assert.That(() => BrepPrimitives.CreateNonManifoldLinearSweep(source, selection, new(0, 0, 1), 5))
            .Throws<ArgumentException>();
        await Assert.That(Snapshot(source)).IsEqualTo(input);
    }

    /// <summary>Keeps the outward slab geometry and leaves the source stock intact.</summary>
    [Test]
    public async Task Should_keep_the_eleven_face_negative_distance_outward_control()
    {
        var source = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 10);
        var input = Snapshot(source);
        var selection = new BrepSweepSelection(source, faces: [ReadHorizontalFace(source, 0)]);
        var result = BrepPrimitives.CreateNonManifoldLinearSweep(source, selection, new(0, 0, 1), -5);
        var heights = result.Vertices.ToArray().Select(vertex => vertex.Point.Z).ToArray();
        await Assert.That((result.Faces.Length, result.Edges.Length, result.Vertices.Length)).IsEqualTo((11, 20, 12));
        await Assert.That(heights.Min()).IsEqualTo(-5);
        await Assert.That(heights.Max()).IsEqualTo(10);
        await Assert.That(result.GetVolume(1e-8)).IsEqualTo(1500).Within(1e-6);
        await Assert.That(Snapshot(source)).IsEqualTo(input);
    }

    /// <summary>Leaves both sweep directions available to a face with two exterior sides.</summary>
    [Test]
    [Arguments(2d)]
    [Arguments(-2d)]
    public async Task Should_sweep_an_open_sheet_either_way(double distance)
    {
        var sheet = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 2, 3);
        var selection = new BrepSweepSelection(sheet, faces: [new(0)]);
        var product = BrepPrimitives.CreateNonManifoldLinearSweep(sheet, selection, new(0, 0, 1), distance);
        var heights = product.Vertices.ToArray().Select(vertex => vertex.Point.Z).ToArray();
        await Assert.That(heights.Min()).IsEqualTo(Math.Min(0, distance));
        await Assert.That(heights.Max()).IsEqualTo(Math.Max(0, distance));
    }

    /// <summary>Uses the source tolerance as the strict inward cutoff, even for separate topology.</summary>
    [Test]
    public async Task Should_keep_the_source_clearance_at_equality_and_refuse_the_next_depth()
    {
        const double clearance = .25;
        var source = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 10).WithTolerance(clearance);
        var selection = new BrepSweepSelection(source, faces: [ReadHorizontalFace(source, 0)]);
        var joined = BrepPrimitives.CreateNonManifoldLinearSweep(source, selection, new(0, 0, 1), clearance, BrepSweepJoin.Separate);
        await Assert.That(joined.Faces.Length).IsGreaterThan(source.Faces.Length);
        await Assert.That(() => BrepPrimitives.CreateNonManifoldLinearSweep(source, selection, new(0, 0, 1),
            Math.BitIncrement(clearance), BrepSweepJoin.Separate)).Throws<ArgumentException>();
    }

    private static BrepFaceId ReadHorizontalFace(Brep body, double z) => new(Enumerable.Range(0, body.Faces.Length)
        .Single(index => body.GetFace(new(index)).Surface.ControlPoints.ToArray().All(point => point.Z == z)));

    private static string Snapshot(Brep body) => JsonSerializer.Serialize(BrepConverter.ToRecordWithRadialUses(body));
}
