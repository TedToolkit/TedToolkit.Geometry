// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts an_extension_runs_past_no_side_of_the_body in solidcore-ops/src/stop.rs.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class StopExtensionTests
{
    private static readonly PlanarSurface3d WallPlane = new(default, new(1, 0, 0), new(0, 0, 1));
    private static readonly Point3d Inside = new(3, 0, 1);

    /// <summary>Stops on all three stair faces and preserves the source face through portable exchange.</summary>
    [Test]
    public async Task Should_stop_the_rectangle_at_the_native_stair()
    {
        var original = Wall(2);
        var extension = Wall(100);
        var tool = Folded([(-1, 20), (5, 20), (5, 30), (11, 30)]);
        var result = Required(BrepOperations.StopExtension(Record(extension), Record(original), [Inside], Record(tool)));
        var retained = await CheckSheet(result, 250, 30);
        await Assert.That(retained.Vertices.ToArray().Any(vertex => Near(vertex.Point, new(5, 0, 20)))).IsTrue();
        await Assert.That(retained.Vertices.ToArray().Any(vertex => Near(vertex.Point, new(5, 0, 30)))).IsTrue();
        await Assert.That(original.GetFaceArea(new(0))).IsEqualTo(20d).Within(1e-9);
        await Assert.That(extension.GetFaceArea(new(0))).IsEqualTo(1000d).Within(1e-8);
        await Assert.That(tool.Faces.Length).IsEqualTo(3);
    }

    /// <summary>Refuses the native backward-leaning riser because the retained material runs past it.</summary>
    [Test]
    public async Task Should_refuse_the_native_leaning_riser()
    {
        var extension = Record(Wall(100));
        var original = Record(Wall(2));
        var tool = Record(Folded([(-1, 20), (6, 20), (3, 30), (11, 30)]));
        await Assert.That(() => BrepOperations.StopExtension(extension, original, [Inside], tool))
            .Throws<NotSupportedException>().WithMessageMatching("*retained piece runs past*");
    }

    /// <summary>Keeps the complete starting rectangle and stops at a plain full-width tool face.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_stop_at_a_horizontal_lid_on_an_exact_affine_chart(bool splineChart)
    {
        var result = Required(BrepOperations.StopExtension(Record(Wall(100, splineChart)),
            Record(Wall(2, splineChart)), [Inside], Record(Folded([(-1, 20), (11, 20)]))));
        await CheckSheet(result, 200, 20);
    }

    /// <summary>A seed inside the original picks the lower piece by its true trimmed distance.</summary>
    [Test]
    public async Task Should_pick_the_nearer_trimmed_piece_when_the_lid_is_inside_the_query_halo()
    {
        const double tolerance = 1e-8;
        const double lid = 2 + 1d / 262144;
        var seed = new Point3d(3, 0, 2 - 1d / 1048576);
        var original = Wall(2, splineChart: true, tolerance);
        var extension = Wall(100, splineChart: true, tolerance);
        var tool = Folded([(-1, lid), (11, lid)]);
        var imprinted = extension.Imprint(tool, tolerance);
        await Assert.That(imprinted.Faces.Length).IsEqualTo(2);
        var distance = lid - seed.Z;
        var distances = Enumerable.Range(0, imprinted.Faces.Length).Select(i =>
            imprinted.ClosestPointOnFace(new(i), seed, tolerance: 0)?.Distance ?? double.PositiveInfinity).Order().ToArray();
        await Assert.That(distances[0]).IsEqualTo(0d).Within(1e-12);
        await Assert.That(distances[1]).IsEqualTo(distance).Within(1e-12);

        var stopped = Required(BrepOperations.StopExtension(Record(extension), Record(original), [seed], Record(tool), tolerance));
        await CheckSheet(stopped, 10 * lid, lid);
    }

    /// <summary>Returns null after a real corner cut when a split piece of the far boundary remains reachable.</summary>
    [Test]
    public async Task Should_return_null_when_a_far_edge_descendant_is_kept()
    {
        var extension = Wall(100);
        // z = 90 + 2x meets the left side and divides the authored top edge at x = 5.
        var tool = Folded([(-1, 88), (11, 112)]);
        var imprinted = extension.Imprint(tool);
        await Assert.That(imprinted.Faces.Length).IsEqualTo(2);
        await Assert.That(imprinted.Vertices.ToArray().Any(vertex => Near(vertex.Point, new(5, 0, 100)))).IsTrue();
        var result = BrepOperations.StopExtension(Record(extension), Record(Wall(2)), [Inside], Record(tool));
        await Assert.That(result).IsNull();
    }

    /// <summary>Distinguishes a real cut through the original from a stopping face outside the extension.</summary>
    [Test]
    public async Task Should_refuse_original_overlap_and_return_null_for_no_cut()
    {
        var extension = Record(Wall(100));
        var original = Record(Wall(2));
        var low = Record(Folded([(-1, 1), (11, 1)]));
        var aside = Record(Folded([(40, 20), (60, 20)]));
        await Assert.That(() => BrepOperations.StopExtension(extension, original, [Inside], low))
            .Throws<NotSupportedException>().WithMessageMatching("*already meets the original sheet*");
        await Assert.That(BrepOperations.StopExtension(extension, original, [Inside], aside)).IsNull();
    }

    /// <summary>Rejects a two-sided growth, missing or nonfinite seeds, and pre-cancellation.</summary>
    [Test]
    public async Task Should_validate_the_extension_and_inside_points()
    {
        var extension = Record(Wall(100));
        var wider = Record(BrepPrimitives.CreatePlanarRectangle(WallPlane, new Bounds2d(0, 0, 12, 100)));
        var original = Record(Wall(2));
        var lid = Record(Folded([(-1, 20), (13, 20)]));
        await Assert.That(() => BrepOperations.StopExtension(wider, original, [Inside], lid))
            .Throws<NotSupportedException>().WithMessageMatching("*exactly one side*");
        await Assert.That(() => BrepOperations.StopExtension(extension, original, [], lid)).Throws<ArgumentException>();
        await Assert.That(() => BrepOperations.StopExtension(extension, original, [new(double.NaN, 0, 1)], lid)).Throws<ArgumentException>();
        await Assert.That(() => BrepOperations.StopExtension(extension, original, [Inside], lid, cancellationToken: new(true)))
            .Throws<OperationCanceledException>();
    }

    private static Brep Wall(double height, bool splineChart = false, double tolerance = Brep.DefaultTolerance)
    {
        var box = new Bounds2d(0, 0, 10, height);
        if (!splineChart)
            return BrepPrimitives.CreatePlanarRectangle(WallPlane, box);
        if (!Frame3d.TryCreateOrthonormal(WallPlane.Origin, WallPlane.AxisU, WallPlane.AxisV, out var frame))
            throw new InvalidOperationException("The spline fixture has an orthogonal X-Z chart.");
        return BrepPrimitives.CreateSurfaceSheet(BSplineSurface.CreatePlanePatch(frame, box), tolerance: tolerance);
    }

    private static Brep Folded((double X, double Z)[] profile)
    {
        var curves = new ICurve3d[profile.Length - 1];
        for (var i = 0; i < curves.Length; i++)
            curves[i] = new LineSegment3d(new(profile[i].X, -1, profile[i].Z), new(profile[i + 1].X, -1, profile[i + 1].Z));
        return BrepPrimitives.CreateExtrusion(curves, new(0, 1, 0), 2, capEnds: false);
    }

    private static BrepRecord Record(Brep body) => BrepConverter.ToRecordWithRadialUses(body);

    private static bool Near(Point3d first, Point3d second) => first.OffsetFrom(second).Length <= 1e-9;

    private static BrepStopExtensionRecordResult Required(BrepStopExtensionRecordResult? result) =>
        result ?? throw new InvalidOperationException("The source fixture must stop the extension.");

    private static async Task<Brep> CheckSheet(BrepStopExtensionRecordResult result, double area, double top)
    {
        result.Body.ValidateTopology(requireMatchingTrimParameters: true);
        var sheet = BrepConverter.ToKernel(result.Body, validateTopology: true);
        await Assert.That(sheet.IsSheet).IsTrue();
        await Assert.That(sheet.CheckTopology()).IsEmpty();
        await Assert.That(result.FaceSources.Length).IsEqualTo(sheet.Faces.Length);
        await Assert.That(result.FaceSources.All(face => face.Index == 0)).IsTrue();
        var total = Enumerable.Range(0, sheet.Faces.Length).Sum(i => sheet.GetFaceArea(new(i)));
        await Assert.That(total).IsEqualTo(area).Within(1e-6);
        var bounds = sheet.GetBounds(BrepBoundsMode.Tight, modelTolerance: 0);
        await Assert.That(bounds.Min.Z).IsEqualTo(0d).Within(1e-9);
        await Assert.That(bounds.Max.Z).IsEqualTo(top).Within(1e-6);
        return sheet;
    }
}
