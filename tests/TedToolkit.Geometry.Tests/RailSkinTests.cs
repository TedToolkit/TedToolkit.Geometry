// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the railed and birail Ops cases against the pinned Rust implementation.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class RailSkinTests
{
    [Test]
    public async Task Should_sweep_a_planar_strip_through_the_portable_operations()
    {
        var expected = (await ReadNative())["birail-strip"];
        var profile = CurveConverter.ToRecord(Line(default, new(10, 0, 0)));
        var left = CurveConverter.ToRecord(Line(default, new(0, 20, 0)));
        var right = CurveConverter.ToRecord(Line(new(10, 0, 0), new(10, 20, 0)));
        var swept = BrepOperations.CreateTwoRailSweep([profile], left, right, new(1e-6));
        swept.Body.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(swept.Body, validateTopology: true);
        await Assert.That(body.IsOrientedSheet).IsTrue();
        await Assert.That(swept.Body.Faces[0].Plane is not null).IsTrue();
        await Assert.That(swept.WireCount).IsEqualTo(3);
        await Assert.That(body.GetSurfaceArea(1e-7)).IsEqualTo(expected[0]).Within(1e-8);
        await Assert.That(swept.RailBounds.Max()).IsEqualTo(expected[1]).Within(1e-9);
        await Assert.That(swept.RailBounds.Max()).IsLessThanOrEqualTo(1e-6);
        await Assert.That(EdgeGap(body, new(5, 20, 0))).IsEqualTo(expected[2]).Within(1e-9);
    }

    [Test]
    [Arguments("birail-scale", 0, 4.5)]
    [Arguments("birail-stretch", 1, 2.25)]
    public async Task Should_scale_or_stretch_the_profile_between_diverging_reordered_rails(string key, int fit, double height)
    {
        var expected = (await ReadNative())[key];
        var first = Line(new(10, 0, 0), new(20, 20, 0));
        var second = Line(default, new(0, 20, 0));
        var swept = BrepPrimitives.CreateTwoRailSweep([Bump()], first, second, new(1e-6, (RailFit)fit));
        await Assert.That(expected[0]).IsLessThanOrEqualTo(1e-6);
        await Assert.That(swept.RailBounds.Max()).IsLessThanOrEqualTo(1e-6);
        await Assert.That(EdgeGap(swept.Body, new(10, 20, height))).IsEqualTo(expected[1]).Within(1e-8);
        await Assert.That(EdgeGap(swept.Body, new(5, 0, 2.25))).IsEqualTo(expected[2]).Within(1e-8);
    }

    [Test]
    public async Task Should_refine_the_skin_and_bound_two_curved_rails_over_the_whole_sweep()
    {
        var expected = (await ReadNative())["birail-curved"];
        var a = Cubic(default, new(0, 7, 1), new(-1, 14, -1), new(0, 20, 0));
        var b = Cubic(new(10, 0, 0), new(12, 7, 0), new(13, 14, 1), new(12, 20, 0));
        var result = BrepPrimitives.CreateTwoRailSweep([Bump()], a, b, new(1e-3));
        await Assert.That(result.WireCount).IsGreaterThan(3);
        await Assert.That(expected[0]).IsLessThanOrEqualTo(1e-3);
        await Assert.That(result.RailBounds.Max()).IsLessThanOrEqualTo(1e-3);
        await Assert.That(EdgeGap(result.Body, a.Evaluate(1))).IsEqualTo(expected[1]).Within(1e-8);
        await Assert.That(EdgeGap(result.Body, b.Evaluate(1))).IsEqualTo(expected[2]).Within(1e-8);
        for (var i = 0; i <= 16; i++)
        {
            await Assert.That(EdgeGap(result.Body, a.Evaluate(i / 16d))).IsLessThanOrEqualTo(result.RailBounds[0] + 1e-8);
            await Assert.That(EdgeGap(result.Body, b.Evaluate(i / 16d))).IsLessThanOrEqualTo(result.RailBounds[1] + 1e-8);
        }
    }

    [Test]
    public async Task Should_certify_rational_guides_and_a_rational_profile_through_a_quarter_turn()
    {
        var expected = (await ReadNative())["birail-rational"];
        const double tolerance = 1e-3;
        var a = RationalGuide(0);
        var b = RationalGuide(10);
        var profile = new BSplineCurve(3, [default, new(2, 0, 3), new(8, 0, 3), new(10, 0, 0)],
            [0, 0, 0, 0, 1, 1, 1, 1], [1, .85, 1.2, 1]);
        var swept = BrepPrimitives.CreateTwoRailSweep([profile], a, b, new(tolerance));
        var record = BrepConverter.ToRecordWithRadialUses(swept.Body);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(body.Faces[0].Surface.Weights.IsEmpty).IsFalse();
        await Assert.That(swept.WireCount).IsGreaterThan(3);
        await Assert.That(expected[0]).IsLessThanOrEqualTo(tolerance);
        await Assert.That(swept.RailBounds.Max()).IsLessThanOrEqualTo(tolerance);
        await Assert.That(EdgeGap(body, a.Evaluate(1))).IsEqualTo(expected[1]).Within(1e-8);
        await Assert.That(EdgeGap(body, b.Evaluate(1))).IsEqualTo(expected[2]).Within(1e-8);
        for (var i = 0; i <= 16; i++)
        {
            await Assert.That(SheetGap(body, a.Evaluate(i / 16d))).IsLessThanOrEqualTo(swept.RailBounds[0] + 1e-8);
            await Assert.That(SheetGap(body, b.Evaluate(i / 16d))).IsLessThanOrEqualTo(swept.RailBounds[1] + 1e-8);
        }

        static BSplineCurve RationalGuide(double x) => new(2, [new(x, 0, 0), new(x, 10, 0), new(x, 10, 10)],
            [0, 0, 0, 1, 1, 1], [1, Math.Sqrt(.5), 1]);
    }

    [Test]
    public async Task Should_sweep_a_nonplanar_profile_without_flattening_its_end_curve()
    {
        var expected = (await ReadNative())["birail-spatial"];
        var profile = Cubic(default, new(2, 1, 1), new(8, -.7, 3), new(10, 0, 0));
        var result = BrepPrimitives.CreateTwoRailSweep([profile], Line(default, new(0, 20, 0)),
            Line(new(10, 0, 0), new(10, 20, 0)), new(1e-6));
        var body = result.Body;
        await Assert.That(result.RailBounds.Max()).IsEqualTo(expected[0]).Within(1e-8);
        await Assert.That(EdgeGap(body, new(5, 20.1125, 1.5))).IsEqualTo(expected[1]).Within(1e-8);
        await Assert.That(body.GetSurfaceArea(1e-7)).IsEqualTo(expected[2]).Within(1e-6);
    }

    [Test]
    public async Task Should_certify_a_guide_moving_backward_across_the_surface_and_rail_knots()
    {
        var expected = (await ReadNative())["rail-diagonal"];
        const double tolerance = 1e-7;
        var rail = new BSplineCurve(1, [new(4, 0, 0), new(2.11, 6.3, 0), new(1, 10, 0)], [0, 0, .63, 1, 1]);
        var made = BrepPrimitives.CreateRailLoft([Section(0), Section(4), Section(10)], [rail], new(tolerance));
        await Assert.That(made.Body.GetSurfaceArea(1e-8)).IsEqualTo(expected[0]).Within(1e-7);
        await Assert.That(EdgeGap(made.Body, new(5, 10, 0))).IsEqualTo(expected[1]).Within(1e-8);
        await Assert.That(made.WireCount).IsEqualTo(5);
        await Assert.That(made.RailBounds[0]).IsLessThan(tolerance);
        for (var i = 0; i <= 16; i++)
            await Assert.That(SheetGap(made.Body, rail.Evaluate(i / 16d))).IsLessThanOrEqualTo(made.RailBounds[0] + 1e-9);

        static RailLoftSection Section(double y) => new(new(new(0, y, 0), new(0, 1, 0)),
            [new BSplineCurve(1, [new(0, y, 0), new(2.5, y, 0), new(10, y, 0)], [0, 0, .25, 1, 1])]);
    }

    [Test]
    [Arguments(false, "rail-frustum", 3)]
    [Arguments(true, "rail-two-guides", 5)]
    public async Task Should_loft_and_cap_the_authored_frustum_sections(bool useTwoRails, string key, int wires)
    {
        var expected = (await ReadNative())[key];
        RailLoftSection[] sections = useTwoRails ? [Square(1, 0), Square(1.5, 5), Square(2, 10)] : [Square(1, 0), Square(2, 10)];
        var options = new RailSkinOptions(1e-6, CapEnds: true);
        var first = Line(new(1, -1, 0), new(2, -2, 10));
        var second = Line(new(-1, 1, 0), new(-2, 2, 10));
        var refs = useTwoRails ? new ICurve3d[] { first, second } : [first];
        var inputs = sections.Select(section => new RailLoftSectionRecord(
            new(section.Plane.Origin.X, section.Plane.Origin.Y, section.Plane.Origin.Z), new(0, 0, 1),
            [.. section.Curves.Select(CurveConverter.ToRecord)])).ToArray();
        var result = BrepOperations.CreateRailLoft(inputs, refs.Select(CurveConverter.ToRecord).ToArray(), options);
        result.Body.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(result.Body, validateTopology: true);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(result.WireCount).IsEqualTo(wires);
        await Assert.That(result.RailBounds.Length).IsEqualTo(refs.Length);
        await Assert.That(result.RailBounds.Max()).IsLessThanOrEqualTo(options.Tolerance);
        await Assert.That(body.GetVolume(1e-8)).IsEqualTo(expected[0]).Within(1e-6);
        await Assert.That(body.GetSurfaceArea(1e-8)).IsEqualTo(expected[1]).Within(1e-6);
        await Assert.That(body.Faces.Length).IsEqualTo((int)expected[2]);
    }

    [Test]
    public async Task Should_keep_the_hole_open_in_a_capped_multi_loop_loft()
    {
        var expected = (await ReadNative())["rail-hollow"];
        var guide = Line(new(2, -2, 0), new(2, -2, 8));
        var loft = BrepPrimitives.CreateRailLoft([Hollow(0), Hollow(8)], [guide], new(1e-6, CapEnds: true));
        var record = BrepConverter.ToRecordWithRadialUses(loft.Body);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.GetVolume(1e-8)).IsEqualTo(expected[0]).Within(1e-6);
        await Assert.That(body.GetSurfaceArea(1e-8)).IsEqualTo(expected[1]).Within(1e-6);
        await Assert.That(body.Faces.Length).IsEqualTo((int)expected[2]);
        await Assert.That(body.Faces.ToArray().Count(face => face.Loops.Length == 2)).IsEqualTo(2);

        var material = body.ClassifyPoint(new(1.5, 0, 4));
        var hole = body.ClassifyPoint(new(0, 0, 4));
        var outside = body.ClassifyPoint(new(5, 0, 4));
        await Assert.That(hole.Location).IsEqualTo(BrepPointLocation.Region);
        await Assert.That(hole.Region).IsEqualTo(outside.Region);
        await Assert.That(material.Location).IsEqualTo(BrepPointLocation.Region);
        await Assert.That(material.Region).IsNotEqualTo(hole.Region);

        static RailLoftSection Hollow(double z)
        {
            var outer = Square(2, z);
            Point3d[] hole = [new(1, -1, z), new(-1, -1, z), new(-1, 1, z), new(1, 1, z)];
            return outer with { Curves = [.. outer.Curves, .. Enumerable.Range(0, 4)
                .Select(i => (ICurve3d)Line(hole[i], hole[(i + 1) % 4]))] };
        }
    }

    [Test]
    public async Task Should_report_the_wire_limit_and_reject_a_closed_sweep_profile()
    {
        var native = await ReadNative();
        var expected = native["rail-wire-limit"];
        var rail = Cubic(new(1, -1, 0), new(4, -4, 3), new(0, 0, 7), new(2, -2, 10));
        var error = await Assert.That(() => BrepPrimitives.CreateRailLoft([Square(1, 0), Square(2, 10)], [rail],
            new(1e-9, CapEnds: true, MaximumWires: 3))).Throws<RailSkinToleranceException>();
        await Assert.That(error!.Tolerance).IsEqualTo(expected[0]);
        await Assert.That(error.ReachedBound).IsGreaterThan(error.Tolerance);
        await Assert.That(expected[1]).IsGreaterThan(expected[0]);
        await Assert.That(error.WireCount).IsEqualTo((int)expected[2]);

        await Assert.That(native["birail-closed"][0]).IsEqualTo(1d);
        await Assert.That(() => BrepPrimitives.CreateTwoRailSweep([Line(default, new(10, 0, 0)), Line(new(10, 0, 0), default)],
            Line(default, new(0, 20, 0)), Line(new(10, 0, 0), new(10, 20, 0)), new(1e-6))).Throws<NotSupportedException>();
    }

    private static double EdgeGap(Brep body, Point3d point)
    {
        var closest = double.PositiveInfinity;
        foreach (var edge in body.Edges)
            if (edge.Curve.DropPoint(point, interval: edge.Interval).Solution is { } foot)
                closest = Math.Min(closest, foot.Distance);
        return closest;
    }

    private static double SheetGap(Brep body, Point3d point)
    {
        var closest = double.PositiveInfinity;
        foreach (var face in body.Faces)
            if (face.Surface.TryDropPoint(point, out var foot))
                closest = Math.Min(closest, foot.Distance);
        return closest;
    }

    private static RailLoftSection Square(double r, double z)
    {
        Point3d[] corners = [new(r, -r, z), new(r, r, z), new(-r, r, z), new(-r, -r, z)];
        return new(new(new(0, 0, z), new(0, 0, 1)), [.. Enumerable.Range(0, 4).Select(i => (ICurve3d)Line(corners[i], corners[(i + 1) % 4]))]);
    }

    private static LineSegment3d Line(Point3d start, Point3d end) => new(start, end);

    private static BSplineCurve Bump() => Cubic(default, new(2, 0, 3), new(8, 0, 3), new(10, 0, 0));

    private static BSplineCurve Cubic(Point3d a, Point3d b, Point3d c, Point3d d) =>
        new(3, [a, b, c, d], [0, 0, 0, 0, 1, 1, 1, 1]);

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("section_blend", "TEDTOOLKIT_SECTION_BLEND_REFERENCE");
}
