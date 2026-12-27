// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Geometry witnesses from kernel-solidcore/src/surface_extend.rs for law strips.

namespace TedToolkit.Geometry.Tests;

internal sealed class LawStripSheetParityTests
{
    // surface_extend.rs::a_law_extension_off_a_cylinder. Check both seam
    // traversals on a non-unit chart and keep the translated-only entry strict.
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_sew_the_quarter_cone_on_the_original_rational_clock(bool exchangeAxes)
    {
        var wall = Quarter(10, 20, 0);
        BrepEdgeId edge = new(exchangeAxes ? 1 : 2);
        var sheet = BrepPrimitives.CreateSurfaceSheet(exchangeAxes ? wall.SwapUV() : wall)
            .WithFaceMassAttribute(new(0), new(2, 1)).WithEdgeMassAttribute(edge, new(3, 2));
        var angle = exchangeAxes ? -Math.PI / 6 : Math.PI / 6;
        await Assert.That(() => sheet.ExtendSheetByTranslatedStrip(edge, 5, angle)).Throws<NotSupportedException>();
        var grown = sheet.ExtendSheetByLawStrip(edge, 5, angle);
        await CheckSeam(sheet, grown, edge);
        var cone = grown.Body.GetFace(grown.GeneratedFace);
        await Assert.That(cone.FirstSideIsReversed).IsEqualTo(exchangeAxes);
        await Assert.That(cone.NurbsForm.DomainU).IsEqualTo((2d, 6d));
        await Assert.That(cone.NurbsForm.DomainV).IsEqualTo((0d, 1d));
        await Assert.That(cone.NurbsForm.Weights.SequenceEqual(wall.Weights)).IsTrue();
        var height = 20 + 5 * Math.Cos(Math.PI / 6);
        await Near(cone.NurbsForm.Evaluate(2, 1), new(12.5, 0, height));
        await Near(cone.NurbsForm.Evaluate(6, 1), new(0, 12.5, height));
        var expected = 100 * Math.PI + Math.PI / 4 * 22.5 * 5;
        await Assert.That(grown.Body.GetSurfaceArea(1e-8)).IsEqualTo(expected).Within(1e-6);
    }

    // a_law_extension_of_a_trimmed_curved_edge, using the exact complete
    // cut as a natural side. The far fit refines the seam basis as well.
    [Test]
    public async Task Should_keep_the_source_rim_when_the_two_sewn_charts_have_different_knots()
    {
        var wall = Quarter(12, 15, 5);
        var sheet = BrepPrimitives.CreateSurfaceSheet(wall);
        var grown = sheet.ExtendSheetByLawStrip(new(2), 3, 0);
        await CheckSeam(sheet, grown, new(2));
        var strip = grown.Body.GetFace(grown.GeneratedFace).NurbsForm;
        await Assert.That(strip.KnotsU.Length).IsGreaterThan(wall.KnotsU.Length);
        await Assert.That(grown.Body.GetFace(grown.KeptFace).NurbsForm.KnotsU.SequenceEqual(wall.KnotsU)).IsTrue();
        await Near(strip.Evaluate(2, 1), new(12, 15d / 13, 15 + 36d / 13));
        await Near(strip.Evaluate(6, 1), new(0, 12, 13));
        var worst = 0d;
        for (var i = 0; i <= 64; i++)
        {
            var t = 2 + i / 16d;
            var point = wall.Evaluate(t, 9);
            await Near(strip.Evaluate(t, 0), point);
            var x = point.X / 12;
            var y = point.Y / 12;
            var step = 3 / Math.Sqrt(144 + 25 * x * x);
            var wanted = new Point3d(point.X - 5 * x * y * step, point.Y + 5 * x * x * step, point.Z + 12 * step);
            worst = Math.Max(worst, strip.Evaluate(t, 1).OffsetFrom(wanted).Length);
        }
        await Assert.That(worst).IsLessThan(RuledStripGeometry.GetFarEdgeTolerance(Math.Sqrt(513), 3));
    }

    // a_law_extension_up_to_a_target_short_of_a_fold_or_far_out, using the
    // corresponding ruling lengths 4 and 12 on the two sides of the fold.
    [Test]
    public async Task Should_keep_the_inward_frustum_and_refuse_a_fold_or_a_second_use()
    {
        var sheet = BrepPrimitives.CreateSurfaceSheet(Quarter(10, 20, 0));
        var angle = -Math.PI / 3;
        var grown = sheet.ExtendSheetByLawStrip(new(2), 4, angle);
        await CheckSeam(sheet, grown, new(2));
        await Assert.That(grown.Body.GetSurfaceArea(1e-8)).IsEqualTo(Math.PI * (120 - 2 * Math.Sqrt(3))).Within(1e-6);
        await Assert.That(() => sheet.ExtendSheetByLawStrip(new(2), 12, angle)).Throws<ArithmeticException>();
        await Assert.That(() => grown.Body.ExtendSheetByLawStrip(grown.Seam, 1, 0)).Throws<NotSupportedException>();
        await Assert.That(sheet.IsLaminaEdge(new(2))).IsTrue();
    }

    [Test]
    public async Task Should_refuse_a_partial_side_a_collapsed_strip_or_cancelled_work()
    {
        var wall = Quarter(10, 20, 0);
        var window = BrepPrimitives.CreateSurfaceSheet(wall, new(3, 0, 5, 8));
        await Assert.That(() => window.ExtendSheetByLawStrip(new(2), 5, Math.PI / 6)).Throws<NotSupportedException>();
        var sheet = BrepPrimitives.CreateSurfaceSheet(wall);
        await Assert.That(() => sheet.ExtendSheetByLawStrip(new(2), sheet.Tolerance / 2, 0)).Throws<NotSupportedException>();
        await Assert.That(() => sheet.ExtendSheetByLawStrip(new(2), 5, double.NaN)).Throws<ArgumentOutOfRangeException>();
        using var stopped = new CancellationTokenSource();
        stopped.Cancel();
        await Assert.That(() => sheet.ExtendSheetByLawStrip(new(2), 5, 0, stopped.Token)).Throws<OperationCanceledException>();
        await Assert.That(sheet.Faces.Length).IsEqualTo(1);
    }

    private static async Task CheckSeam(Brep source, BrepSheetStripExtension grown, BrepEdgeId selected)
    {
        var body = grown.Body;
        await Assert.That(grown.Seam).IsEqualTo(selected);
        await Assert.That(grown.KeptFace.Index).IsEqualTo(0);
        await Assert.That(grown.GeneratedFace.Index).IsEqualTo(1);
        await Assert.That(body.Faces.Length).IsEqualTo(2);
        await Assert.That(body.Edges.Length).IsEqualTo(7);
        await Assert.That(body.Vertices.Length).IsEqualTo(6);
        await Assert.That(body.GetEdge(selected).Interval).IsEqualTo(source.GetEdge(selected).Interval);
        await Assert.That(body.GetEdge(selected).MassAttribute).IsEqualTo(source.GetEdge(selected).MassAttribute);
        await Assert.That(body.GetFace(grown.KeptFace).MassAttribute).IsEqualTo(source.GetFace(new(0)).MassAttribute);
        await Assert.That(body.GetFace(grown.GeneratedFace).MassAttribute).IsNull();
        await Assert.That(body.GetRadialEdgeUses(selected).Length).IsEqualTo(2);
        await Assert.That(body.IsOrientedSheet).IsTrue();
        await Assert.That(body.CheckTopology().Length).IsEqualTo(0);
        await Assert.That(body.CheckToleranceGaps(BrepToleranceScope.Stitched).Passes).IsTrue();
    }

    private static BSplineSurface Quarter(double radius, double height, double drop)
    {
        var w = Math.Sqrt(.5);
        return new(2, 1,
            [new(radius, 0, 0), new(radius, 0, height), new(radius, radius, 0), new(radius, radius, height - drop),
                new(0, radius, 0), new(0, radius, height - drop)],
            [2, 2, 2, 6, 6, 6], [-1, -1, 9, 9], [1, 1, w, w, 1, 1]);
    }

    private static async Task Near(Point3d actual, Point3d expected)
    {
        await Assert.That(actual.X).IsEqualTo(expected.X).Within(1e-9);
        await Assert.That(actual.Y).IsEqualTo(expected.Y).Within(1e-9);
        await Assert.That(actual.Z).IsEqualTo(expected.Z).Within(1e-9);
    }
}
