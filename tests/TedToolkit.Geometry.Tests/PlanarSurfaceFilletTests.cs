// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Ports wr21288_mirrored_sections_once.rs using the free-surface fillet entry point and the original splines.

namespace TedToolkit.Geometry.Tests;

internal sealed class PlanarSurfaceFilletTests
{
    [Test]
    public async Task Mirrored_complement_between_two_free_planes_matches_the_pinned_cylinder_at_every_section()
    {
        var first = BSplineSurface.CreateBilinear(new(0, 0, 0), new(10, 0, 0), new(0, 10, 0), new(10, 10, 0));
        var second = Wall(0);
        await Assert.That(ExactRoundBuilder.TryCreatePlanarSurfaceFillet(first, second, 2, 2, .01, new(true, true), out var sheet)).IsTrue();
        await Assert.That(sheet!.Faces.Length).IsEqualTo(1);
        await Assert.That(sheet.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        var form = sheet.Faces[0].Surface;
        var firstEnd = form.Evaluate(0, 0).Y;
        var lastEnd = form.Evaluate(1, 0).Y;
        await Assert.That(Math.Min(firstEnd, lastEnd)).IsEqualTo(-5).Within(1e-8);
        await Assert.That(Math.Max(firstEnd, lastEnd)).IsEqualTo(15).Within(1e-8);
        for (var i = 0; i <= 16; i++)
        for (var j = 0; j <= 16; j++)
        {
            var p = form.Evaluate(i / 16d, j / 16d);
            await Assert.That(double.Hypot(p.X - 5, p.Z)).IsEqualTo(2).Within(1e-8);
            if (j == 8)
                await Assert.That(double.Hypot(p.X - (5 + Math.Sqrt(2)), p.Z + Math.Sqrt(2))).IsLessThan(1e-8);
        }
    }

    [Test]
    public async Task Original_offset_domains_must_intersect_and_a_negative_offset_selects_the_other_side()
    {
        var a = BSplineSurface.CreateBilinear(new(0, 0, 0), new(10, 0, 0), new(0, 10, 0), new(10, 10, 0));
        await Assert.That(ExactRoundBuilder.TryCreatePlanarSurfaceFillet(a, Wall(12), 2, 2, .01, default, out var apart)).IsFalse();
        await Assert.That(apart).IsNull();
        await Assert.That(ExactRoundBuilder.TryCreatePlanarSurfaceFillet(a, a, 2, -2, .01, default, out var parallel)).IsFalse();
        await Assert.That(parallel).IsNull();
        await Assert.That(ExactRoundBuilder.TryCreatePlanarSurfaceFillet(a, Wall(2), -2, 2, .01, default, out var skin)).IsTrue();
        var form = skin!.Faces[0].Surface;
        foreach (var t in new[] { 0d, .5, 1d })
        {
            var p = form.Evaluate(.5, t);
            await Assert.That(double.Hypot(p.X - 3, p.Z + 2)).IsEqualTo(2).Within(1e-8);
        }
        await Assert.That(() => ExactRoundBuilder.TryCreatePlanarSurfaceFillet(a, a, 2, 2, .01, default, out _,
            new(true))).Throws<OperationCanceledException>();
    }

    [Test]
    public async Task Translating_the_supports_preserves_both_domain_rejection_and_the_accepted_round()
    {
        const double x = 1e8, z = 1e8;
        var first = BSplineSurface.CreateBilinear(new(x, 0, z), new(x + 10, 0, z), new(x, 10, z), new(x + 10, 10, z));
        var tilted = BSplineSurface.CreateBilinear(new(x, 0, z), new(x + 10, 0, z + .00001),
            new(x, 10, z), new(x + 10, 10, z + .00001));
        await Assert.That(ExactRoundBuilder.TryCreatePlanarSurfaceFillet(first, tilted, 2, 2, .01, default, out var beyondEdge)).IsFalse();
        await Assert.That(beyondEdge).IsNull();

        var wall = Wall(0).Transform(Transform3d.CreateTranslation(new(x, 0, z)));
        await Assert.That(ExactRoundBuilder.TryCreatePlanarSurfaceFillet(first, wall, 2, 2, .01, new(true, true), out var round)).IsTrue();
        var middle = round!.Faces[0].Surface.Evaluate(.5, .5);
        await Assert.That(middle.X - x).IsEqualTo(5 + Math.Sqrt(2)).Within(1e-7);
        await Assert.That(middle.Y).IsEqualTo(5).Within(1e-7);
        await Assert.That(middle.Z - z).IsEqualTo(-Math.Sqrt(2)).Within(1e-7);
    }

    private static BSplineSurface Wall(double y) =>
        BSplineSurface.CreateBilinear(new(5, y, -5), new(5, y, 5), new(5, y + 10, -5), new(5, y + 10, 5));
}
