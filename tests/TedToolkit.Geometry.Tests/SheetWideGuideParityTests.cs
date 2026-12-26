// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts trim_extend/curved.rs::a_moved_edge_off_its_surface_between_the_points_read_is_refused.

namespace TedToolkit.Geometry.Tests;

internal sealed class SheetWideGuideParityTests
{
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_recognize_the_authored_line_in_a_cut_isocurve_with_extra_support_knots(bool reverse)
    {
        double[] u = [-2, -2, -2, -2, .. Enumerable.Range(-1, 10).Select(x => (double)x),
            8.30, 8.32, 8.34, 8.36, 8.38, .. Enumerable.Range(9, 9).Select(x => (double)x), 18, 18, 18, 18];
        double[] v = [0, 0, 0, 0, 1, 2, 3, 4, 5, 6, 6.92, 6.96, 7, 7.04, 7.08, 8, 9, 10, 10, 10, 10];
        var controls = new List<Point3d>();
        for (var i = 0; i < u.Length - 4; i++)
            for (var j = 0; j < v.Length - 4; j++)
                controls.Add(new(Mean(u, i), Mean(v, j), u[i] == 8.3 && v[j] == 6.92 ? .0001 : 0));
        var support = new BSplineSurface(3, 3, controls.ToArray(), u, v);
        var sheet = BrepPrimitives.CreateSurfaceSheet(support, new(0, 2, 16, 5), 1e-6);
        var guide = (BSplineCurve)sheet.GetEdge(new(2)).Curve;
        var trimmed = reverse ? guide.Reverse() : guide;
        var line = Brep.ReadMovedSheetGuide(trimmed, sheet.Tolerance);
        await Assert.That(line.Degree).IsEqualTo(1);
        await Assert.That(line.DomainStart).IsEqualTo(trimmed.DomainStart);
        await Assert.That(line.DomainEnd).IsEqualTo(trimmed.DomainEnd);
        var point = line.Evaluate(line.DomainStart + .52125 * (line.DomainEnd - line.DomainStart));
        await Assert.That(point.X).IsEqualTo(reverse ? 7.66 : 8.34).Within(1e-12);
        await Assert.That(point.Y).IsEqualTo(5d).Within(1e-12);
        await Assert.That(point.Z).IsEqualTo(0d);

        static double Mean(double[] knots, int i) => (knots[i + 1] + knots[i + 2] + knots[i + 3]) / 3;
    }

    [Test]
    public async Task Should_keep_genuine_speed_changes_and_nonuniform_weights_on_the_authored_clock()
    {
        double[] knots = [0, 0, 0, .25, .75, 1, 1, 1];
        Point3d[] poles = [default, new(.125, 0, 0), new(.5, 0, 0), new(.875, 0, 0), new(1, 0, 0)];
        var elevated = new BSplineCurve(2, poles, knots, [2, 2, 2, 2, 2]).Reparameterize(new(2, 10));
        var line = Brep.ReadMovedSheetGuide(elevated, 1e-6);
        await Assert.That(line.Degree).IsEqualTo(1);
        await Assert.That(line.Evaluate(4).X).IsEqualTo(.25);
        await Retains(new(2, poles, knots, [2, 2, 2, double.BitIncrement(2), 2]));
        await Retains(new(2, poles, [0, 0, 0, .3, .75, 1, 1, 1]));
        await Retains(new(2, [default, new(.25, 0, 0), new(.5, 0, 0), new(.75, 0, 0), new(1, 0, 0)],
            [0, 0, 0, .5, .5, 1, 1, 1]));
        poles[2] = new(.5, 1e-20, 0);
        await Retains(new(2, poles, knots));
        poles[2] = new(.5, .1, 0);
        await Retains(new(2, poles, knots));
        poles[2] = new(.51, 0, 0);
        await Retains(new(2, poles, knots));
    }

    [Test]
    public async Task Should_keep_authored_corners_and_subscale_changes_in_control_spacing()
    {
        await Retains(new(1, [default, new(.5, 0, 0), new(.5, 1, 0)], [0, 0, .5, 1, 1]));
        await Retains(new(2, [default, new(.125, 0, 0), new(.5, .1, 0), new(.8, .1, 0), new(1, .1, 0)],
            [0, 0, 0, .5, .5, 1, 1, 1]));
        await Retains(new(2, [default, new(1.25e-11, 0, 0), new(5e-11 + 1e-20, 0, 0), new(8.75e-11, 0, 0), new(1e-10, 0, 0)],
            [0, 0, 0, .25, .75, 1, 1, 1]));
        await Retains(BSplineCurve.FromControlNet(2, [default, new(1, 0, 0), new(2, 0, 0), new(3, 0, 0)],
            [-2, -1, 0, 1, 2, 3, 4]));
        var translated = new BSplineCurve(2, [new(1e10, 0, 0), new(1e10 + .125, 0, 0), new(1e10 + .5 + 1e-5, 0, 0),
            new(1e10 + .875, 0, 0), new(1e10 + 1, 0, 0)], [0, 0, 0, .25, .75, 1, 1, 1]);
        await Retains(translated);
    }

    private static async Task Retains(BSplineCurve guide) =>
        await Assert.That(ReferenceEquals(Brep.ReadMovedSheetGuide(guide, 1e-6), guide)).IsTrue();
}
