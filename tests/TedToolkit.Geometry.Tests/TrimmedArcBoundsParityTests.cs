// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Ports curve/curve/p6.rs::interval_hull_box_of_a_short_arc_is_the_arcs_not_its_circles.

namespace TedToolkit.Geometry.Tests;

internal sealed class TrimmedArcBoundsParityTests
{
    [Test]
    public async Task Should_separate_opposite_tooth_tips_while_enclosing_each_arc_of_the_same_circle()
    {
        ICurve3d circle = new Circle3d(Frame3d.Identity, 38);
        var turn = circle.DomainEnd - circle.DomainStart;
        var near = await Enclose(0, .01);
        var far = await Enclose(.5, .51);
        await Assert.That(near.Min.X - far.Max.X).IsGreaterThan(1e-3);
        await Assert.That(near.Size.X).IsLessThan(1d);
        await Assert.That(near.Size.Y).IsLessThan(3d);
        var whole = await Enclose(0, 1);
        await Assert.That(Math.Abs(whole.Size.X - 76)).IsLessThan(1e-9);
        await Assert.That(Math.Abs(whole.Size.Y - 76)).IsLessThan(1e-9);

        async Task<Bounds3d> Enclose(double start, double end)
        {
            var range = new ParameterInterval(circle.DomainStart + start * turn, circle.DomainStart + end * turn);
            await Assert.That(circle.TryGetTightBounds(range, 1e-10, out var box)).IsTrue();
            for (var i = 0; i <= 16; i++)
            {
                var point = circle.Evaluate(range.Min + range.Length * i / 16);
                await Assert.That(box.Contains(point, 1e-12)).IsTrue();
            }
            return box;
        }
    }
}
