// SPDX-FileCopyrightText: Copyright (c) 2026 SolidCraft contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the free bend ends in crates/feature-sheet-metal/src/flat/tests.rs.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.OpsTests;

internal sealed class SheetOutlineEndTests
{
    private const double NeutralRadius = 2 + .44 * 2;
    private const double Allowance = Math.PI / 2 * NeutralRadius;

    // a_free_end_follows_both_panels_outlines_through_the_bend
    [Test]
    public async Task Should_follow_the_two_slanted_sides_through_the_virtual_sharp()
    {
        var sheet = Slanted();
        var json = JsonSerializer.Serialize(sheet);
        await Assert.That(json.Contains("\"$type\":\"outline\"", StringComparison.Ordinal)).IsTrue();
        var flat = Develop(sheet);
        await Assert.That(JsonSerializer.Serialize(sheet)).IsEqualTo(json);
        var zone = flat.Bends.Single();
        var loop = PlanarProfileConverter.ToKernel(zone.Region).Outer;
        await Assert.That(loop.IsClosed(1e-9)).IsTrue();
        await Assert.That(loop.GetSignedArea().Value).IsGreaterThan(0);
        await Assert.That(new Point2d(zone.Near.Start.X, zone.Near.Start.Y).DistanceTo(new(-3, 4))).IsLessThan(1e-9);
        await Assert.That(new Point2d(zone.Far.Start.X, zone.Far.Start.Y).DistanceTo(new(3, 4 - Allowance))).IsLessThan(1e-9);
        var points = loop.Segments.SelectMany(s => Enumerable.Range(0, 41).Select(i => s.Evaluate(i / 40d)))
            .Where(p => p.X < 50 && p.Y < 4 - 1e-6 && p.Y > 4 - Allowance + 1e-6).ToArray();
        await Assert.That(points.Length).IsGreaterThan(40);
        await Assert.That(points.Max(p =>
        {
            var along = p.Y >= 4 - Allowance / 2
                ? -3 + 3 * Math.Tan((4 - p.Y) / NeutralRadius)
                : 3 - 3 * Math.Tan((Allowance - 4 + p.Y) / NeutralRadius);
            return Math.Abs(p.X - along);
        })).IsLessThan(2e-3);
        await Assert.That(points.Min(p => p.DistanceTo(new(0, 4 - Allowance / 2)))).IsLessThan(2e-3);
        var curve = loop.Segments.OfType<ProfileBezier>().Single(s => s.Start.DistanceTo(new(-3, 4)) < 1e-9);
        var tangent = curve.Controls[1].OffsetFrom(curve.Start);
        var turn = Math.Atan2(tangent.X, -tangent.Y) - Math.Atan(.75);
        await Assert.That(turn * 180 / Math.PI).IsEqualTo(9.2992).Within(1e-3);
    }

    // a_straight_side_split_at_a_vertex_bounds_the_band_as_one_side
    [Test]
    public async Task Should_stop_the_band_at_the_same_slit_side_even_when_split()
    {
        var whole = Corners(false);
        var split = Corners(true);
        await Assert.That(whole.Any(p => p.DistanceTo(new(-3, 4)) < 2e-3)).IsTrue();
        await Assert.That(whole.Any(p => p.DistanceTo(new(1.5, -2)) < 2e-3)).IsTrue();
        await Assert.That(whole.Length).IsEqualTo(split.Length);
        await Assert.That(whole.Zip(split).All(pair => pair.First.DistanceTo(pair.Second) < 1e-9)).IsTrue();

        static Point2d[] Corners(bool split)
        {
            List<Coordinate2> slit = [new(1.5, -2)];
            if (split)
                slit.Add(new(-1.5, 2));
            slit.AddRange([new(-13.5, 18), new(-15, 18), new(0, -2), new(0, -60), new(100, -60), new(100, -2)]);
            slit.Reverse();
            var plate = Polygon([new(-60, -80), new(140, -80), new(140, 60), new(-60, 60)]) with
                { Holes = [Polygon([.. slit]).Outer] };
            var band = Develop(Slanted(plate)).Trims.Single(t => t.Panel == 0);
            return PlanarProfileConverter.ToKernel(band.Region).Outer.Segments.Select(s => s.Start).ToArray();
        }
    }

    // a_square_free_end_follows_its_outlines_straight_across
    [Test]
    public async Task Should_make_the_same_rectangular_zone_as_two_notches()
    {
        var outline = Develop(Square(new SheetBendReliefRecord.Outline())).Bends.Single().Region;
        var notch = Develop(Square(new SheetBendReliefRecord.Notch())).Bends.Single().Region;
        await Assert.That(JsonSerializer.Serialize(outline)).IsEqualTo(JsonSerializer.Serialize(notch));
        await Assert.That(outline.Outer.Segments.All(s => s is ProfileLineRecord)).IsTrue();
    }

    // an_outline_that_turns_back_before_the_sharp_is_refused
    // a_free_end_laid_out_too_far_to_carry_within_its_tolerance_is_refused
    [Test]
    public async Task Should_distinguish_a_return_to_the_tangent_from_a_fit_failure()
    {
        var turns = Slanted(Polygon([default, new(100, 0), new(100, 60), new(-45, 60), new(-3, 4), new(-2, 3), new(-1, 5)]));
        var error = (await Assert.That(() => Develop(turns)).Throws<SheetOutlineEndException>())!;
        await Assert.That(error.Joint).IsEqualTo(0);
        await Assert.That(error.AtStart).IsTrue();
        await Assert.That(error.Failure).IsEqualTo(SheetOutlineEndFailure.OutlineEnd);
        var sheet = Slanted();
        var far = (await Assert.That(() => Develop(sheet, 1e12)).Throws<SheetOutlineEndException>())!;
        await Assert.That(far.Joint).IsEqualTo(0);
        await Assert.That(far.AtStart).IsTrue();
        await Assert.That(far.Failure).IsEqualTo(SheetOutlineEndFailure.OutlineFit);
        await Assert.That(Develop(sheet).Bends.Length).IsEqualTo(1);
        await Assert.That(() => SheetDevelopmentOperations.Develop(sheet, cancellationToken: new(true)))
            .Throws<OperationCanceledException>();
    }

    [Test]
    public async Task Should_bridge_separate_sharps_and_go_straight_if_an_end_is_off_its_outline()
    {
        var sheet = Slanted(shift: 2);
        var zone = PlanarProfileConverter.ToKernel(Develop(sheet).Bends.Single().Region);
        await Assert.That(zone.Outer.Segments.OfType<ProfileLine>().Any(s =>
            s.Start.DistanceTo(new(0, 4 - Allowance / 2)) < 1e-9 &&
            s.End.DistanceTo(new(2, 4 - Allowance / 2)) < 1e-9)).IsTrue();
        var joint = sheet.Joints[0];
        var offset = (SheetConnectionRecord.Bend)joint.Connection with { Far = new(6, 100) };
        var off = sheet with { Joints = [joint with { Connection = offset }] };
        var straight = Develop(off).Bends.Single().Region.Outer.Segments;
        await Assert.That(straight.Length).IsEqualTo(4);
        await Assert.That(straight.All(s => s is ProfileLineRecord)).IsTrue();
    }

    [Test]
    public async Task Should_carry_a_curved_corner_to_the_sharp_and_leave_unrelated_curves_alone()
    {
        var sheet = Square(new SheetBendReliefRecord.Outline());
        var corner = new ProfileArcRecord(new(4, 4), 4, Math.PI, Math.PI / 2);
        var plate = Polygon([new(4, 0), new(100, 0), new(100, 60), new(0, 60), new(0, 4)]);
        var rounded = plate with { Outer = new(plate.Outer.Segments.SetItem(4, corner)) };
        var affected = sheet with { Panels = sheet.Panels.SetItem(0, sheet.Panels[0] with { Region = rounded }) };
        await CheckCarried(affected, circular: true);
        var conic = new ProfileConicRecord(new(0, 4), default, new(4, 0), Math.Sqrt(.5));
        await CheckCarried(WithSide(conic), circular: true);
        await CheckCarried(WithSide(new ProfileBezierRecord([new(0, 4), default, new(4, 0)])), circular: false);

        // A tangent datum has no sharp to follow. Trimming both tails needs no side walk either.
        var joint = affected.Joints[0];
        var tangent = (SheetConnectionRecord.Bend)joint.Connection with
        {
            Datum = SheetBendDatumRecord.Tangent, TrimFirstTail = true, Near = new(4, 100),
        };
        var trimmed = affected with { Joints = [joint with { Connection = tangent }] };
        await Assert.That(Develop(trimmed).Bends.Single().Region.Outer.Segments.Length).IsEqualTo(4);

        var hole = new PlanarProfileLoopRecord([new ProfileArcRecord(new(40, 30), 5, 0, -Math.PI),
            new ProfileArcRecord(new(40, 30), 5, -Math.PI, -Math.PI)]);
        var drilled = sheet.Panels[0].Region with { Holes = [hole] };
        var unrelated = sheet with { Panels = sheet.Panels.SetItem(0, sheet.Panels[0] with { Region = drilled }) };
        await Assert.That(Develop(unrelated).Bends.Single().Region.Outer.Segments.Length).IsEqualTo(4);

        SheetDefinitionRecord WithSide(ProfileSegmentRecord side)
        {
            var region = plate with { Outer = new(plate.Outer.Segments.SetItem(4, side)) };
            return sheet with { Panels = sheet.Panels.SetItem(0, sheet.Panels[0] with { Region = region }) };
        }

        static async Task CheckCarried(SheetDefinitionRecord input, bool circular)
        {
            // Invert BendMap::carry at neutral radius 3 and outer radius 4. The
            // original side is a quarter circle or a quadratic through the same endpoints.
            var loop = PlanarProfileConverter.ToKernel(Develop(input).Bends.Single().Region).Outer;
            await Assert.That(loop.IsClosed(1e-9)).IsTrue();
            await Assert.That(loop.GetSignedArea().Value).IsGreaterThan(0);
            var points = loop.Segments.OfType<ProfileBezier>()
                .SelectMany(curve => Enumerable.Range(0, 17).Select(i => curve.Evaluate(i / 16d))).ToArray();
            await Assert.That(points.Length).IsGreaterThan(17);
            await Assert.That(points.Min(p => p.DistanceTo(new(0, 4)))).IsLessThan(1e-8);
            await Assert.That(points.Min(p => p.DistanceTo(new(4, 4 - 3 * Math.PI / 4)))).IsLessThan(1e-8);
            await Assert.That(points.Max(p =>
            {
                var y = 4 - 4 * Math.Tan((4 - p.Y) / 3);
                if (circular)
                    return Math.Abs(new Point2d(p.X, y).DistanceTo(new(4, 4)) - 4);
                var t = Math.Sqrt(Math.Clamp(p.X / 4, 0, 1));
                return Math.Abs(y - 4 * (1 - t) * (1 - t));
            })).IsLessThan(2e-3);
        }
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_refuse_a_spline_rejoining_the_tangent_before_the_sharp(bool onLine)
    {
        var sheet = Square(new SheetBendReliefRecord.Outline());
        var plate = Polygon([default, new(100, 0), new(100, 60), new(0, 60), new(0, 4), new(1, 4)]);
        var side = new ProfileBezierRecord([new(0, 4), new(.5, onLine ? 4 : 3), new(1, 4)]);
        var region = plate with { Outer = new(plate.Outer.Segments.SetItem(4, side)) };
        var input = sheet with { Panels = sheet.Panels.SetItem(0, sheet.Panels[0] with { Region = region }) };
        var error = await Assert.That(() => Develop(input)).Throws<SheetOutlineEndException>();
        await Assert.That(error!.Failure).IsEqualTo(SheetOutlineEndFailure.OutlineEnd);
        await Assert.That(error.AtStart).IsTrue();
        await Assert.That(error.Joint).IsEqualTo(0);
    }

    private static SheetDefinitionRecord Slanted(PlanarProfileRegionRecord? plate = null, double shift = 0) =>
        Bracket(.44, plate ?? Polygon([default, new(100, 0), new(100, 60), new(-45, 60)]),
            Polygon([new(shift, 0), new(15 + shift, -20), new(100, -20), new(100, 0)]),
            new(Math.PI / 2, 2, true, SheetBendDatumRecord.Sharp, new(-3, 100), new(3 + shift, 100))
            {
                StartRelief = new SheetBendReliefRecord.Outline(),
                EndRelief = new SheetBendReliefRecord.Notch(),
            });

    private static SheetDefinitionRecord Square(SheetBendReliefRecord relief) =>
        Bracket(.5, SheetLayoutTests.Rectangle(0, 0, 100, 60), SheetLayoutTests.Rectangle(0, -20, 100, 20),
            new(Math.PI / 2, 2, true, SheetBendDatumRecord.Sharp, new(0, 100), new(0, 100))
            {
                TrimSecondTail = true, StartRelief = relief, EndRelief = relief,
            });

    private static SheetDefinitionRecord Bracket(double k, PlanarProfileRegionRecord plate, PlanarProfileRegionRecord flange,
        SheetConnectionRecord.Bend bend)
    {
        var chart = RigidTransform2d.Create(1.1, new(7, -3));
        var second = chart.Transform(PlanarProfileConverter.ToKernel(flange));
        return new(2, k, [new("plate", new SheetPanelSurfaceRecord.Plane(), plate),
            new("flange", new SheetPanelSurfaceRecord.Plane(), PlanarProfileConverter.ToRecord(second))],
            [new(new(0, default, new(1, 0)), new(1, new(7, -3), new(chart.Cosine, chart.Sine)), bend)]);
    }

    private static PlanarProfileRegionRecord Polygon(Coordinate2[] points) =>
        new(new([.. points.Select((p, i) => new ProfileLineRecord(p, points[(i + 1) % points.Length]))]), []);

    private static SheetDevelopmentRecord Develop(SheetDefinitionRecord sheet, double x = 0) =>
        RoundTrip(SheetDevelopmentOperations.Develop(RoundTrip(sheet), [new(0, new(1, 0, new(x, 0)))]));

    private static T RoundTrip<T>(T value) => JsonSerializer.Deserialize<T>(JsonSerializer.Serialize(value))!;
}
