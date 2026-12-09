// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the chord-to-arc and bent-section rail loft fixtures in solidcore/tests/loft_rails.rs.

namespace TedToolkit.Geometry.Tests;

internal sealed class RailLoftStraightRimPairingTests
{
    private const double Tolerance = 1e-6;

    [Test]
    [Arguments(false, false)]
    [Arguments(true, false)]
    [Arguments(false, true)]
    [Arguments(true, true)]
    public async Task Should_pair_a_straight_rim_with_a_quarter_circle_under_three_guides(bool reverse, bool cubic)
    {
        var (sections, rails, middleParameter, expectedMiddle) = Fixture(reverse, cubic);
        var result = BrepPrimitives.CreateRailLoft(sections, rails, new(Tolerance));
        var body = result.Body;

        await Assert.That(result.RailBounds.Length).IsEqualTo(3);
        await Assert.That(result.RailBounds.All(bound => bound >= 0 && bound <= Tolerance)).IsTrue();
        await Assert.That(body.IsManifoldSolid).IsFalse();
        await Assert.That(body.CheckTopology()).IsEmpty();
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((1, 4, 4));

        var surface = body.GetFace(new(0)).NurbsForm;
        await Assert.That(surface.CheckControlNet()).IsEqualTo(SplineSurfaceControlNetIssues.None);
        var (u0, u1) = surface.DomainU;
        var (v0, v1) = surface.DomainV;
        for (var i = 0; i <= 4; i++)
        {
            var v = double.Lerp(v0, v1, i / 4d);
            var chord = surface.Evaluate(reverse ? u1 : u0, v);
            var arc = surface.Evaluate(reverse ? u0 : u1, v);
            await Assert.That(chord.Z).IsEqualTo(0d).Within(1e-10);
            await Assert.That(chord.X + chord.Y).IsEqualTo(10d).Within(1e-10);
            await Assert.That(arc.Z).IsEqualTo(40d).Within(1e-10);
            await Assert.That(double.Hypot(arc.X, arc.Y)).IsEqualTo(10d).Within(1e-10);
        }

        var middle = surface.Evaluate(double.Lerp(u0, u1, .5), double.Lerp(v0, v1, middleParameter));
        await Assert.That(middle.X).IsEqualTo(expectedMiddle.X).Within(Tolerance);
        await Assert.That(middle.Y).IsEqualTo(expectedMiddle.Y).Within(Tolerance);
        await Assert.That(middle.Z).IsEqualTo(expectedMiddle.Z).Within(Tolerance);
    }

    [Test]
    public async Task Should_refuse_to_reweight_the_pinned_bent_rim()
    {
        var (sections, rails, _, _) = Fixture(reverse: false, cubic: false, bent: true);
        await Assert.That(() => BrepPrimitives.CreateRailLoft(sections, rails, new(Tolerance)))
            .Throws<NotSupportedException>();
    }

    [Test]
    public async Task Should_refuse_opposite_rim_traversals_when_both_end_guides_share_a_station_location()
    {
        var (sections, rails, _, _) = Fixture(reverse: false, cubic: true);
        var lower = (BSplineCurve)sections[0].Curves[0];
        sections[0] = sections[0] with { Curves = [lower.Reverse()] };

        // The two end guides both interpolate to the same transverse parameter at the middle station.
        var error = await Assert.That(() => BrepPrimitives.CreateRailLoft(sections, rails, new(Tolerance)))
            .Throws<ArgumentException>();
        await Assert.That(error?.Message).IsEqualTo("Three or more rails must guide locations that span the station plane.");
    }

    private static (RailLoftSection[] Sections, ICurve3d[] Rails, double MiddleParameter, Point3d ExpectedMiddle) Fixture(
        bool reverse, bool cubic, bool bent = false)
    {
        var weight = Math.Sqrt(.5);
        var lower = cubic
            ? new BSplineCurve(3, [ChordAt(0), ChordAt(11d / 48), ChordAt(-1d / 8), ChordAt(1)], [0, 0, 0, 0, 1, 1, 1, 1])
            : new BSplineCurve(2, [ChordAt(0), bent ? new(10, 10, 0) : ChordAt(.5), ChordAt(1)], [0, 0, 0, 1, 1, 1]);
        var upper = new BSplineCurve(2, [new(10, 0, 40), new(10, 10, 40), new(0, 10, 40)], [0, 0, 0, 1, 1, 1], [1, weight, 1]);
        // The cubic's third control is outside the chord. The derivative numerator has
        // positive Bernstein coefficients on both halves, before and after reweighting.
        // Both cubic parameterizations reach the chord fraction 1/9 at the parameter 1/3.
        var parameter = cubic ? 1d / 3 : .5;
        var chordMiddle = ChordAt(cubic ? 1d / 9 : .5);
        var left = (1 - parameter) * (1 - parameter);
        var right = parameter * parameter;
        var center = 2 * weight * parameter * (1 - parameter);
        var arcMiddle = new Point3d(10 * (left + center) / (left + center + right),
            10 * (right + center) / (left + center + right), 40);
        if (cubic)
            upper = upper.ElevateDegree(3);
        var normal = new Vector3d(0, 0, 1);
        RailLoftSection[] sections = [new(new(default, normal), [lower]), new(new(new(0, 0, 40), normal), [upper])];
        ICurve3d[] rails =
        [
            Guide(new(10, 0, 0), new(10, 0, 40)),
            Guide(new(0, 10, 0), new(0, 10, 40)),
            Guide(chordMiddle, arcMiddle),
        ];
        if (reverse)
        {
            sections = [sections[1] with { Curves = [upper.Reverse()] }, sections[0] with { Curves = [lower.Reverse()] }];
            parameter = 1 - parameter;
        }
        return (sections, rails, parameter, new((chordMiddle.X + arcMiddle.X) / 2, (chordMiddle.Y + arcMiddle.Y) / 2, 20));

        static Point3d ChordAt(double fraction) => new(10 * (1 - fraction), 10 * fraction, 0);
        LineSegment3d Guide(Point3d first, Point3d last) => reverse ? new(last, first) : new(first, last);
    }
}
