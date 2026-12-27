// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Single-side plane cases in kernel-solidcore/src/surface_extend.rs.

namespace TedToolkit.Geometry.Tests;

internal sealed class LawStripVaryingPlaneTests
{
    // law_up_to_tools keeps the connected piece on the picked side. On this
    // 10 x 10 panel z = 2 + y/4 gives a first hit at 4 + y/2, area 65.
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_stop_a_tilted_translation_at_distinct_lengths_on_the_authored_clock(bool reverse)
    {
        var sheet = BrepPrimitives.CreateSurfaceSheet(new BSplineSurface(1, 1,
            [new(0, 0, 0), new(0, 10, 0), new(10, 0, 0), new(10, 10, 0)], [2, 2, 8, 8], [-4, -4, 6, 6]))
            .WithEdgeMassAttribute(new(1), new(3, 2));
        if (reverse)
            sheet = sheet.ReverseSheetOrientation();

        var sign = reverse ? -1d : 1d;
        var scale = 1 / Math.Sqrt(17);
        var target = new Plane3d(new(0, 0, 2 * sign), new(0, -scale, 4 * scale * sign));
        var growth = sheet.ExtendSheetByLawStripToPlane(new(1), Math.PI / 6, target);
        await Check(sheet, growth, new(1), 165);
        var strip = growth.Body.GetFace(growth.GeneratedFace).NurbsForm;
        await Assert.That(strip.DomainU).IsEqualTo((-4d, 6d));
        await Assert.That(strip.DomainV).IsEqualTo((0d, 1d));
        for (var i = 0; i <= 10; i++)
        {
            var distance = 4 + i * .5;
            var x = distance * Math.Cos(Math.PI / 6);
            var z = sign * distance * .5;
            await Near(strip.Evaluate(i - 4, 0), new(10, i, 0));
            await Near(strip.Evaluate(i - 4, .5), new(10 + x / 2, i, z / 2));
            await Near(strip.Evaluate(i - 4, 1), new(10 + x, i, z));
        }
    }

    // The end rulings both hit z=26.5. The interior of the quarter cylinder
    // rises higher: the far edge is the rational image z=24+(x+y)/4.
    [Test]
    public async Task Should_cut_a_rational_translation_even_when_the_two_ends_suggest_a_constant_length()
    {
        var sheet = Quarter();
        var scale = 1 / Math.Sqrt(18);
        var target = new Plane3d(new(0, 0, 24), new(-scale, -scale, 4 * scale));
        var growth = sheet.ExtendSheetByLawStripToPlane(new(2), 0, target);
        // Extra area = 10 ∫[4 + 2.5(cos θ + sin θ)] dθ over the quarter turn.
        await Check(sheet, growth, new(2), 120 * Math.PI + 50);
        var strip = growth.Body.GetFace(growth.GeneratedFace).NurbsForm;
        await Assert.That(strip.DomainU).IsEqualTo((2d, 6d));
        var radius = 10 / Math.Sqrt(2);
        await Near(strip.Evaluate(4, 1), new(radius, radius, 24 + radius / 2));
        var source = sheet.GetFace(new(0)).NurbsForm;
        for (var i = 0; i <= 32; i++)
        {
            var t = 2 + i / 8d;
            var p = source.Evaluate(t, 9);
            await Near(strip.Evaluate(t, 0), p);
            await Near(strip.Evaluate(t, 1), new(p.X, p.Y, 24 + (p.X + p.Y) / 4));
        }
    }

    [Test]
    public async Task Should_refuse_a_partial_interior_hit_and_a_skew_cut_across_turning_rulings()
    {
        var wall = Quarter();
        // z=21.5−(x+y)/8 is ahead at both ends but behind the middle ruling.
        var scale = 1 / Math.Sqrt(66);
        var partial = new Plane3d(new(0, 0, 21.5), new(scale, scale, 8 * scale));
        await Assert.That(() => wall.ExtendSheetByLawStripToPlane(new(2), 0, partial)).Throws<NotSupportedException>();
        // The radial field is not a translation. Independently projecting
        // its weighted poles would change the directions of interior rulings.
        var unit = 1 / Math.Sqrt(17);
        var skew = new Plane3d(new(0, 0, 22), new(-unit, 0, 4 * unit));
        await Assert.That(() => wall.ExtendSheetByLawStripToPlane(new(2), -Math.PI / 3, skew))
            .Throws<NotSupportedException>();
        await Assert.That(wall.Faces.Length).IsEqualTo(1);
    }

    private static Brep Quarter()
    {
        var w = Math.Sqrt(.5);
        return BrepPrimitives.CreateSurfaceSheet(new BSplineSurface(2, 1,
            [new(10, 0, 0), new(10, 0, 20), new(10, 10, 0), new(10, 10, 20), new(0, 10, 0), new(0, 10, 20)],
            [2, 2, 2, 6, 6, 6], [-1, -1, 9, 9], [1, 1, w, w, 1, 1]));
    }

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
