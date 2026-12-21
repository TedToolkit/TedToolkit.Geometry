// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

namespace TedToolkit.Geometry.Tests;

internal sealed class BezierControlBoundsParityTests
{
    [Test]
    public async Task Should_enclose_a_quartic_with_four_uniform_samples_and_overshoot()
    {
        // SolidCore nurbs/b_spline_curve/p2.rs::
        // bounding_box_of_a_quartic_through_evenly_spaced_points_covers_its_overshoot.
        var curve = Bezier([0, 1.75, -2, 2.25, 1]);
        await CheckFourSamples(curve);
        await Assert.That(curve.Evaluate(.9024).X).IsEqualTo(1.2214).Within(1e-4);

        var wire = Wire(curve, new(0, 1));
        var loose = wire.GetEdgeBounds(new(0));
        await Assert.That(loose.Min.X).IsLessThanOrEqualTo(-.2215);
        await Assert.That(loose.Max.X).IsGreaterThanOrEqualTo(1.2215);

        var subdivision = curve.CreateSubdivision(new(ChordHeightTolerance: 1, MinimumParameterRatio: 1));
        await Assert.That(subdivision.Spans.Count).IsEqualTo(1);
        var node = subdivision.Tree.Root!.Bounds;
        await Assert.That(node.Min.X).IsLessThanOrEqualTo(-.2215);
        await Assert.That(node.Max.X).IsGreaterThanOrEqualTo(1.2215);
        await CheckContainment(curve, loose, wire.GetEdgeBounds(new(0), BrepBoundsMode.Tight),
            curve.GetOrientedControlBounds(), node);
    }

    [Test]
    public async Task Should_enclose_a_rational_cubic_with_four_uniform_samples_and_overshoot()
    {
        // x(t) = t - 270 t (t-1/3)(t-2/3)(t-1)/(1+270 t^3).
        // The rational degree-three shortcut has the same sampling ambiguity.
        var curve = Bezier([0, 61d / 3, -208d / 3, 1], [1, 1, 1, 271]);
        await CheckFourSamples(curve);
        var overshoot = curve.Evaluate(.1);
        await Assert.That(overshoot.X).IsEqualTo(3.34 / 1.27).Within(1e-12);

        var wire = Wire(curve, new(0, 1));
        var loose = wire.GetEdgeBounds(new(0));
        await Assert.That(loose.Max.X).IsGreaterThanOrEqualTo(overshoot.X);
        var subdivision = curve.CreateSubdivision(new(ChordHeightTolerance: 1, MinimumParameterRatio: 1));
        await Assert.That(subdivision.Spans.Count).IsEqualTo(1);
        var node = subdivision.Tree.Root!.Bounds;
        await Assert.That(node.Max.X).IsGreaterThanOrEqualTo(overshoot.X);
        await CheckContainment(curve, loose, wire.GetEdgeBounds(new(0), BrepBoundsMode.Tight),
            curve.GetOrientedControlBounds(), node);
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_use_the_endpoint_box_for_a_straight_high_degree_span(bool rational)
    {
        // The pin retains the shortcut for a straight quartic; a rational cubic
        // representing x(t)=t also has its controls inside the endpoint segment.
        var curve = rational ? Bezier([0, .25, .6, 1], [3, 4, 5, 6]) : Bezier([0, .25, .5, .75, 1]);
        var full = Wire(curve, new(0, 1)).GetEdgeBounds(new(0));
        await Assert.That(full.Min).IsEqualTo(new Point3d(0, 0, 0));
        await Assert.That(full.Max).IsEqualTo(new Point3d(1, 0, 0));
        var oriented = curve.GetOrientedControlBounds();
        await Assert.That(oriented.MaximumLength).IsEqualTo(1d).Within(1e-12);
        var root = curve.CreateSubdivision(new(ChordHeightTolerance: 1, MinimumParameterRatio: 1)).Tree.Root!;
        await Assert.That(root.Bounds).IsEqualTo(full);

        // The old control-polygon fallback would return the full-domain box here.
        var range = new ParameterInterval(.125, .875);
        var clipped = Wire(curve, range).GetEdgeBounds(new(0));
        await Assert.That(clipped).IsEqualTo(new Bounds3d(curve.Evaluate(range.Min), curve.Evaluate(range.Max)));
    }

    private static async Task CheckFourSamples(BSplineCurve curve)
    {
        for (var i = 0; i <= 3; i++)
            await Assert.That(curve.Evaluate(i / 3d).X).IsEqualTo(i / 3d).Within(1e-12);
    }

    private static async Task CheckContainment(BSplineCurve curve, Bounds3d loose, Bounds3d tight, PseudoBox3d oriented, Bounds3d tree)
    {
        for (var i = 0; i <= 100; i++)
        {
            var point = curve.Evaluate(i / 100d);
            await Assert.That(loose.Contains(point, 1e-12)).IsTrue();
            await Assert.That(tight.Contains(point, 1e-9)).IsTrue();
            await Assert.That(oriented.Contains(point, 1e-12)).IsTrue();
            await Assert.That(tree.Contains(point, 1e-12)).IsTrue();
        }
    }

    private static BSplineCurve Bezier(double[] x, double[]? weights = null)
    {
        var degree = x.Length - 1;
        var points = x.Select(value => new Point3d(value, 0, 0)).ToArray();
        var knots = new double[2 * x.Length];
        knots.AsSpan(x.Length).Fill(1);
        return new(degree, points, knots, weights ?? []);
    }

    private static Brep Wire(BSplineCurve curve, ParameterInterval interval) =>
        new([new(curve.Evaluate(interval.Min)), new(curve.Evaluate(interval.Max))],
            [new(curve, interval, new(0), new(1))], [], [], [new(new(0), [], [new(0)])], [new(true, [new(0)])]);
}
