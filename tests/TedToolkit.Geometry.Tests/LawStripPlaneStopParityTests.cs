// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Single-side plane cases in kernel-solidcore/src/surface_extend.rs.

namespace TedToolkit.Geometry.Tests;

internal sealed class LawStripPlaneStopParityTests
{
    // a_law_extension_up_to_a_face, a_law_extension_up_to_a_target_short_of_a_fold_or_far_out.
    [Test]
    [Arguments(17)]
    [Arguments(500)]
    public async Task Should_stop_the_whole_strip_on_either_plane_orientation(double x)
    {
        BrepEdgeId edge = new(1);
        var sheet = Square().WithEdgeMassAttribute(edge, new(3, 2));
        foreach (var sign in new[] { -1d, 1d })
        {
            var result = sheet.ExtendSheetByLawStripToPlane(edge, 0, new(new(x, 0, 0), new(sign, 0, 0)));
            await Check(sheet, result, edge, 10 * x);
            var strip = result.Body.GetFace(result.GeneratedFace).NurbsForm;
            await Near(strip.Evaluate(0, 1), new(x, 0, 0));
            await Near(strip.Evaluate(1, 1), new(x, 10, 0));
        }
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_take_the_primary_normal_and_leave_the_source_whole_when_the_plane_also_cuts_it(bool reverse)
    {
        var sheet = Square();
        if (reverse)
            sheet = sheet.ReverseSheetOrientation();
        var sign = reverse ? -1d : 1d;
        var radians = Math.PI / 6;
        var level = sheet.ExtendSheetByLawStripToPlane(new(1), radians, new(new(0, 0, 2 * sign), new(0, 0, 1)));
        await Check(sheet, level, new(1), 140);
        await Near(level.Body.GetFace(level.GeneratedFace).NurbsForm.Evaluate(.5, 1), new(10 + 4 * Math.Cos(radians), 5, 2 * sign));

        var scale = 1 / Math.Sqrt(10);
        var slant = new Plane3d(new(5, 0, 0), new(scale, 0, -3 * sign * scale));
        var cut = sheet.ExtendSheetByLawStripToPlane(new(1), radians, slant);
        var length = 5 / (1.5 - Math.Cos(radians));
        await Check(sheet, cut, new(1), 100 + 10 * length);
        var kept = cut.Body.GetFace(cut.KeptFace).NurbsForm;
        await Near(kept.Evaluate(0, 0), new(0, 0, 0));
        await Near(kept.Evaluate(1, 1), new(10, 10, 0));
        await Near(cut.Body.GetFace(cut.GeneratedFace).NurbsForm.Evaluate(.5, 1),
            new(10 + length * Math.Cos(radians), 5, sign * .5 * length));
    }

    [Test]
    public async Task Should_stop_an_inward_quarter_frustum_before_the_axis_and_refuse_a_target_past_it()
    {
        var w = Math.Sqrt(.5);
        var wall = new BSplineSurface(2, 1,
            [new(10, 0, 0), new(10, 0, 20), new(10, 10, 0), new(10, 10, 20), new(0, 10, 0), new(0, 10, 20)],
            [2, 2, 2, 6, 6, 6], [-1, -1, 9, 9], [1, 1, w, w, 1, 1]);
        var sheet = BrepPrimitives.CreateSurfaceSheet(wall);
        var angle = -Math.PI / 3;
        var cut = sheet.ExtendSheetByLawStripToPlane(new(2), angle, Level(22));
        await Check(sheet, cut, new(2), Math.PI * (120 - 2 * Math.Sqrt(3)));
        var cone = cut.Body.GetFace(cut.GeneratedFace).NurbsForm;
        await Assert.That(cone.DomainU).IsEqualTo((2d, 6d));
        var radial = 10 - 2 * Math.Sqrt(3);
        await Near(cone.Evaluate(2, 1), new(radial, 0, 22));
        await Near(cone.Evaluate(4, 1), new(w * radial, w * radial, 22));
        await Near(cone.Evaluate(6, 1), new(0, radial, 22));
        await Assert.That(() => sheet.ExtendSheetByLawStripToPlane(new(2), angle, Level(26))).Throws<ArithmeticException>();
        await Assert.That(() => sheet.ExtendSheetByLawStripToPlane(new(2), angle, Level(20 + 10 / Math.Sqrt(3))))
            .Throws<ArithmeticException>();
    }

    // law_extensions_refused and the bounded reach in law_up_to. These stops
    // miss the whole strip, start on its edge or leave part of the far edge.
    [Test]
    public async Task Should_refuse_a_miss_or_partial_crossing_and_accept_a_complete_skew_cut()
    {
        var sheet = Square();
        Plane3d AtX(double x) => new(new(x, 0, 0), new(1, 0, 0));
        await Assert.That(() => sheet.ExtendSheetByLawStripToPlane(new(1), 0, AtX(-5))).Throws<NotSupportedException>();
        await Assert.That(() => sheet.ExtendSheetByLawStripToPlane(new(1), 0, AtX(10))).Throws<NotSupportedException>();
        await Assert.That(() => sheet.ExtendSheetByLawStripToPlane(new(1), 0, Level(3))).Throws<NotSupportedException>();
        await Assert.That(() => sheet.ExtendSheetByLawStripToPlane(new(1), 0, AtX(720))).Throws<NotSupportedException>();
        var normal = new Vector3d(Math.Sqrt(.5), Math.Sqrt(.5), 0);
        var partial = new Plane3d(new(15, 0, 0), normal);
        await Assert.That(() => sheet.ExtendSheetByLawStripToPlane(new(1), 0, partial)).Throws<NotSupportedException>();
        var skew = new Plane3d(new(25, 0, 0), normal);
        var stop = sheet.ExtendSheetByLawStripToPlane(new(1), 0, skew);
        await Check(sheet, stop, new(1), 200);
        var strip = stop.Body.GetFace(stop.GeneratedFace).NurbsForm;
        await Near(strip.Evaluate(0, 1), new(25, 0, 0));
        await Near(strip.Evaluate(1, 1), new(15, 10, 0));
        await Assert.That(() => sheet.ExtendSheetByLawStripToPlane(new(1), 0, default)).Throws<ArgumentException>();
        await Assert.That(() => sheet.ExtendSheetByLawStripToPlane(new(1), double.NaN, AtX(17))).Throws<ArgumentOutOfRangeException>();
        using var stopped = new CancellationTokenSource();
        stopped.Cancel();
        await Assert.That(() => sheet.ExtendSheetByLawStripToPlane(new(1), 0, AtX(17), stopped.Token))
            .Throws<OperationCanceledException>();
        await Assert.That(sheet.Faces.Length).IsEqualTo(1);
    }

    private static Plane3d Level(double z) => new(new(0, 0, z), new(0, 0, 1));

    private static Brep Square() => BrepPrimitives.CreateSurfaceSheet(new BSplineSurface(1, 1,
        [new(0, 0, 0), new(0, 10, 0), new(10, 0, 0), new(10, 10, 0)], [0, 0, 1, 1], [0, 0, 1, 1]));

    private static async Task Check(Brep source, BrepSheetStripExtension result, BrepEdgeId edge, double area)
    {
        var body = result.Body;
        await Assert.That(body.GetSurfaceArea(1e-8)).IsEqualTo(area).Within(1e-6);
        await Assert.That(body.Tolerance).IsEqualTo(source.Tolerance);
        await Assert.That(result.Seam).IsEqualTo(edge);
        await Assert.That(body.GetEdge(edge).Interval).IsEqualTo(source.GetEdge(edge).Interval);
        await Assert.That(body.GetEdge(edge).MassAttribute).IsEqualTo(source.GetEdge(edge).MassAttribute);
        await Assert.That(body.GetRadialEdgeUses(edge).Length).IsEqualTo(2);
        await Assert.That(body.Faces.Length).IsEqualTo(2);
        await Assert.That(body.Edges.Length).IsEqualTo(7);
        await Assert.That(body.CheckTopology().Length).IsEqualTo(0);
        await Assert.That(body.CheckToleranceGaps(BrepToleranceScope.Stitched).Passes).IsTrue();
    }

    private static async Task Near(Point3d actual, Point3d expected)
    {
        await Assert.That(actual.X).IsEqualTo(expected.X).Within(1e-9);
        await Assert.That(actual.Y).IsEqualTo(expected.Y).Within(1e-9);
        await Assert.That(actual.Z).IsEqualTo(expected.Z).Within(1e-9);
    }
}
