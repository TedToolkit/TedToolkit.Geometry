// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// WR-21288: the mirrored complementary round is one cylinder over the entire extended rail interval.

namespace TedToolkit.Geometry.Tests;

internal sealed class MirroredRoundSectionTests
{
    [Test]
    [Arguments(true, true)]
    [Arguments(true, false)]
    [Arguments(false, true)]
    [Arguments(false, false)]
    public async Task Rebuilt_sections_keep_the_selected_arc_and_its_center_at_both_ends_and_interior_stations(bool mirror, bool complement)
    {
        var rails = Rails(new(3, -5, 2), new(3, -5, 0), new(5, -5, 2), false);
        await Assert.That(ExactRoundBuilder.TryCreateRebuiltRoundSheet(rails, .01, new(mirror, complement), out var result)).IsTrue();
        var face = result!.Faces[0];
        await Assert.That(result.Faces.Length).IsEqualTo(1);
        await Assert.That(result.Edges.Length).IsEqualTo(4);
        await Assert.That(result.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        var cx = mirror ? 5 : 3;
        var cz = mirror ? 0 : 2;
        var sign = mirror == complement ? 1 : -1;
        for (var i = 0; i <= 16; i++)
        {
            var u = i / 16d;
            for (var j = 0; j <= 16; j++)
            {
                var p = face.Surface.Evaluate(u, j / 16d);
                await Assert.That(double.Hypot(p.X - cx, p.Z - cz)).IsEqualTo(2d).Within(1e-8);
                await Assert.That(p.Y).IsEqualTo(-5 + 20 * u).Within(1e-8);
                if (j == 8)
                {
                    await Assert.That(p.X).IsEqualTo(cx + sign * Math.Sqrt(2)).Within(1e-8);
                    await Assert.That(p.Z).IsEqualTo(cz - sign * Math.Sqrt(2)).Within(1e-8);
                }
            }
            await Assert.That(face.Surface.Evaluate(u, 0).OffsetFrom(rails.FirstRail.Evaluate(u)).Length).IsLessThan(1e-8);
            await Assert.That(face.Surface.Evaluate(u, 1).OffsetFrom(rails.SecondRail.Evaluate(u)).Length).IsLessThan(1e-8);
        }
    }

    [Test]
    public async Task A_complementary_skin_collapses_its_open_tip_without_losing_the_wide_end_section()
    {
        var rails = Rails(new(3, -5, 2), new(3, -5, 0), new(5, -5, 2), true);
        await Assert.That(ExactRoundBuilder.TryCreateRebuiltRoundSheet(rails, .001, new(true, true), out var result)).IsTrue();
        var surface = result!.Faces[0].Surface;
        await Assert.That(result.Edges.Length).IsEqualTo(3);
        var tip = rails.Centerline.Evaluate(0);
        var desired = new Point3d(5 + Math.Sqrt(2), 15, -Math.Sqrt(2));
        await Assert.That(surface.Evaluate(0, .5).OffsetFrom(tip).Length).IsLessThan(1e-8);
        await Assert.That(surface.Evaluate(1, .5).OffsetFrom(desired).Length).IsLessThan(1e-8);
    }

    [Test]
    public async Task A_roundoff_difference_in_the_two_radii_preserves_the_complement_and_a_non_circular_request_is_refused()
    {
        var center = new Point3d(3, -5, 2);
        var first = new Point3d(3, -5, 0);
        var close = Rails(center, first, new(Math.BitIncrement(5d), -5, 2), false);
        await Assert.That(ExactRoundBuilder.TryCreateRebuiltRoundSheet(close, .001, new(true, true), out var round)).IsTrue();
        var point = round!.Faces[0].Surface.Evaluate(.5, .5);
        await Assert.That(point.OffsetFrom(new(5 + Math.Sqrt(2), 5, -Math.Sqrt(2))).Length).IsLessThan(1e-8);
        var unequal = Rails(center, first, new(5.1, -5, 2), false);
        await Assert.That(ExactRoundBuilder.TryCreateRebuiltRoundSheet(unequal, .001, new(true, true), out var absent)).IsFalse();
        await Assert.That(absent).IsNull();
    }

    private static RebuiltRoundRails Rails(Point3d center, Point3d first, Point3d second, bool tip)
    {
        var delta = new Vector3d(0, 20, 0);
        var uv = new BSplineCurve2d(1, [default, new(1, 0)], [0, 0, 1, 1]);
        return new(Trace(center), Trace(first), Trace(second), uv, uv);

        BSplineCurve Trace(Point3d point) => new LineSegment3d(tip ? center : point, point.Along(delta, 1)).ToBSplineCurve();
    }
}