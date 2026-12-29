// SPDX-FileCopyrightText: Copyright (c) 2026 SolidCraft contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts bracket and relief cases from crates/feature-sheet-metal/src/flat/tests.rs at 7fce0d9.
// Obround geometry and the clipping boundary follow flat/layout.rs::{obround, band_extent}.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.OpsTests;

internal sealed class SheetReliefTests
{
    private static readonly SheetPanelPlacementRecord[] Root = [new(0, RigidTransform2dRecord.Identity)];
    private static readonly double BaseDiagonal = Math.Sqrt(100 * 100 + 60 * 60);
    private const double Allowance = Math.PI / 2 * (2 + .5 * 2);

    [Test]
    [Arguments("keep")]
    [Arguments("notch")]
    [Arguments("slot")]
    [Arguments("unrelieved")]
    public async Task Should_match_pinned_bend_trims_and_unrelieved_ends(string name)
    {
        var bend = name switch
        {
            "keep" => Bend(5, 95),
            "notch" => Bend(5, 95) with { StartRelief = new SheetBendReliefRecord.Notch() },
            "slot" => Bend(20, 80) with
            {
                StartRelief = new SheetBendReliefRecord.Slot(30, 1),
                EndRelief = new SheetBendReliefRecord.Slot(2, 1),
            },
            _ => Bend(20, 80) with { EndRelief = new SheetBendReliefRecord.Slot(0, 1) },
        };
        var flat = Develop(Bracket(bend));
        var actual = new List<double> { flat.Trims.Length };
        foreach (var trim in flat.Trims)
        {
            actual.AddRange([trim.Panel, trim.Joint, trim.Tangent.Start.X, trim.Tangent.Start.Y, trim.Tangent.End.X, trim.Tangent.End.Y]);
            AppendRegion(actual, PlanarProfileConverter.ToKernel(trim.Region));
        }
        actual.Add(flat.Unrelieved.Length);
        foreach (var end in flat.Unrelieved)
            actual.AddRange([end.Joint, end.Panel, end.Along]);
        await AssertParity(name, actual, 2e-8);

        var baseTrims = flat.Trims.Where(t => t.Panel == 0).ToArray();
        await Assert.That(baseTrims.Length).IsEqualTo(name == "slot" ? 2 : 1);
        if (name is "notch" or "keep")
        {
            var band = baseTrims[0].Tangent;
            await Assert.That(band.End.X).IsEqualTo(95).Within(1e-10);
            if (name == "notch")
                await Assert.That(band.Start.X).IsLessThan(0);
            else
                await Assert.That(band.Start.X).IsEqualTo(5).Within(1e-10);
        }
        if (name == "slot")
        {
            var band = PolygonBounds(baseTrims[0].Region);
            await Assert.That(band.Min.X).IsLessThan(0);
            await Assert.That(band.Max.Y).IsEqualTo(4).Within(1e-9);
            var slot = PlanarProfileConverter.ToKernel(baseTrims[1].Region);
            var vertices = slot.Outer.Segments.Select(s => s.Start).ToArray();
            await Assert.That(vertices.Min(p => p.X)).IsEqualTo(80).Within(1e-10);
            await Assert.That(vertices.Max(p => p.X)).IsEqualTo(82).Within(1e-10);
            await Assert.That(vertices.Max(p => p.Y)).IsEqualTo(5).Within(1e-10);
            await Assert.That(vertices.Min(p => p.Y)).IsLessThan(0);
        }
        if (name == "unrelieved")
            await Assert.That(flat.Unrelieved.Single()).IsEqualTo(new UnrelievedSheetEndRecord(0, 0, 80));
        else
            await Assert.That(flat.Unrelieved.IsEmpty).IsTrue();
    }

    [Test]
    [Arguments(30d, true, false, false)]
    [Arguments(20d, true, false, false)]
    [Arguments(19.9999995, true, false, false)]
    [Arguments(19.999999, false, true, false)]
    [Arguments(19.999998, false, true, true)]
    [Arguments(0d, false, false, false)]
    public async Task Should_trim_only_a_tail_too_narrow_for_its_slot(double width, bool extend, bool startSlot, bool endSlot)
    {
        // At width 19.999999 the strict run-on < width + EDGE_TOL fails on both sides.
        // Slot placement uses separate comparisons. In binary64, 20 - width - EDGE_TOL
        // is just above zero, while 80 + width + EDGE_TOL rounds to exactly 100.
        foreach (var atStart in new[] { true, false })
        {
            var relief = new SheetBendReliefRecord.Slot(width, 1);
            var flat = Develop(Bracket(Bend(20, 80) with
            {
                StartRelief = atStart ? relief : null,
                EndRelief = atStart ? null : relief,
            }));
            var trims = flat.Trims.Where(t => t.Panel == 0).ToArray();
            var hasSlot = atStart ? startSlot : endSlot;
            await Assert.That(trims.Length).IsEqualTo(hasSlot ? 2 : 1);
            var left = atStart && extend ? 20 - BaseDiagonal : 20;
            var right = !atStart && extend ? 80 + BaseDiagonal : 80;
            await Assert.That(trims[0].Tangent.Start.X).IsEqualTo(left).Within(1e-9);
            await Assert.That(trims[0].Tangent.End.X).IsEqualTo(right).Within(1e-9);
            var band = PlanarProfileConverter.ToKernel(trims[0].Region);
            await Assert.That(band.Outer.GetSignedArea().Value).IsEqualTo(6 * (right - left)).Within(1e-9);
            if (hasSlot)
            {
                var slot = PolygonBounds(trims[1].Region);
                await Assert.That(slot.Min.X).IsEqualTo(atStart ? 20 - width : 80).Within(1e-9);
                await Assert.That(slot.Max.X).IsEqualTo(atStart ? 20 : 80 + width).Within(1e-9);
                await Assert.That(slot.Max.Y).IsEqualTo(5).Within(1e-9);
                await Assert.That(slot.Min.Y).IsLessThan(0);
            }
            if (width == 0)
                await Assert.That(flat.Unrelieved.Single()).IsEqualTo(new UnrelievedSheetEndRecord(0, 0, atStart ? 20 : 80));
            else
                await Assert.That(flat.Unrelieved.IsEmpty).IsTrue();
            await Assert.That(flat.Cuts.IsEmpty).IsTrue();
            var zone = PlanarProfileConverter.ToKernel(flat.Bends.Single().Region);
            await Assert.That(zone.Outer.GetSignedArea().Value).IsEqualTo(60 * Allowance).Within(1e-9);
        }
    }

    [Test]
    [Arguments(11d, 10.1000001, true)]
    [Arguments(13d, 8.3000003, false)]
    public async Task Should_clip_the_sloping_side_before_testing_the_slot_width(double footX, double width, bool extend)
    {
        // The sloping edge from (0, 9) to (footX, -1) meets the band at x = footX * (9 - 1e-6) / 10.
        // Dividing before multiplying changes that value by one ulp and flips each decision.
        Coordinate2[] corners = [new(footX, -1), new(100, -1), new(100, 9), new(0, 9)];
        var region = new PlanarProfileRegionRecord(new([.. corners.Select((p, i) =>
            new ProfileLineRecord(p, corners[(i + 1) % corners.Length]))]), []);
        var sheet = Bracket(Bend(20, 80) with
        {
            Datum = SheetBendDatumRecord.Tangent,
            StartRelief = new SheetBendReliefRecord.Slot(width, 1),
        });
        var flat = Develop(sheet with { Panels = sheet.Panels.SetItem(0, sheet.Panels[0] with { Region = region }) });
        var trim = flat.Trims.Single(t => t.Panel == 0);
        var left = extend ? 20 - Math.Sqrt(100 * 100 + 10 * 10) : 20;
        await Assert.That(trim.Tangent.Start.X).IsEqualTo(left).Within(1e-9);
        await Assert.That(trim.Tangent.End.X).IsEqualTo(80).Within(1e-9);
        var area = PlanarProfileConverter.ToKernel(trim.Region).Outer.GetSignedArea().Value;
        await Assert.That(area).IsEqualTo(2 * (80 - left)).Within(1e-9);
        await Assert.That(flat.Unrelieved.IsEmpty).IsTrue();
    }

    [Test]
    [Arguments(true, false)]
    [Arguments(true, true)]
    [Arguments(false, false)]
    [Arguments(false, true)]
    public async Task Should_round_both_ends_into_their_own_panel_for_either_bend_direction(bool toward, bool reverse)
    {
        var slot = new SheetBendReliefRecord.Obround(2, 1);
        var sheet = RoundTrip(Bracket(Bend(20, 80) with
        {
            TowardMaterial = toward,
            TrimSecondTail = false,
            StartRelief = slot,
            EndRelief = slot,
        }));
        var pose = new RigidTransform2dRecord(reverse ? -1 : 1, 0, default);
        var flat = RoundTrip(SheetDevelopmentOperations.Develop(sheet, [new(0, pose)]));
        await Assert.That(flat.Trims.Length).IsEqualTo(6);
        await Assert.That(flat.Cuts.IsEmpty).IsTrue();
        await Assert.That(flat.Unrelieved.IsEmpty).IsTrue();
        var setback = toward ? 4d : 2d;
        for (var panel = 0; panel < 2; panel++)
        {
            var trims = flat.Trims.Where(t => t.Panel == panel).ToArray();
            await Assert.That(trims.Length).IsEqualTo(3);
            var centerY = panel == 0 ? setback : setback - Allowance;
            var deepY = centerY + (panel == 0 ? 1 : -1);
            var farY = panel == 0 ? 2 * setback - Allowance - 22 : 62;
            foreach (var (trim, left) in new[] { (trims[1], 18d), (trims[2], 80d) })
            {
                var tangent = PlanarProfileConverter.ToKernel(trim.Tangent);
                await Assert.That(tangent.Start.DistanceTo(At(left, deepY))).IsLessThan(1e-9);
                await Assert.That(tangent.End.DistanceTo(At(left + 2, deepY))).IsLessThan(1e-9);
                var region = PlanarProfileConverter.ToKernel(trim.Region);
                await Assert.That(region.Holes.IsEmpty).IsTrue();
                var edges = region.Outer.Segments;
                await Assert.That(edges.Length).IsEqualTo(4);
                var cap = edges.OfType<ProfileArc>().Single();
                await Assert.That(cap.Center.DistanceTo(At(left + 1, centerY))).IsLessThan(1e-9);
                await Assert.That(cap.Radius).IsEqualTo(1).Within(1e-9);
                await Assert.That(cap.SweepRadians).IsEqualTo(Math.PI).Within(1e-9);
                await Assert.That(cap.Evaluate(.5).DistanceTo(At(left + 1, deepY))).IsLessThan(1e-9);
                var lines = edges.OfType<ProfileLine>().ToArray();
                await Assert.That(lines.Length).IsEqualTo(3);
                foreach (var x in new[] { left, left + 2 })
                    await Assert.That(lines.Any(line => line.Start.DistanceTo(At(x, farY)) < 1e-9)).IsTrue();
                await Assert.That(region.Outer.IsClosed(1e-9)).IsTrue();
                var area = 2 * Math.Abs(centerY - farY) + Math.PI / 2;
                await Assert.That(region.Outer.GetSignedArea().Value).IsEqualTo(area).Within(1e-9);
            }
        }

        Point2d At(double x, double y) => reverse ? new(-x, -y) : new(x, y);
    }

    [Test]
    [Arguments(30d, true)]
    [Arguments(20d, true)]
    [Arguments(0d, false)]
    [Arguments(-1d, false)]
    public async Task Should_extend_narrow_obround_tails_and_report_nonpositive_widths(double width, bool extend)
    {
        var slot = new SheetBendReliefRecord.Obround(width, 1);
        var flat = Develop(Bracket(Bend(20, 80) with { StartRelief = slot, EndRelief = slot }));
        await Assert.That(flat.Trims.Length).IsEqualTo(2);
        var tangent = flat.Trims.Single(t => t.Panel == 0).Tangent;
        await Assert.That(tangent.Start.X).IsEqualTo(extend ? 20 - BaseDiagonal : 20).Within(1e-9);
        await Assert.That(tangent.End.X).IsEqualTo(extend ? 80 + BaseDiagonal : 80).Within(1e-9);
        if (extend)
            await Assert.That(flat.Unrelieved.IsEmpty).IsTrue();
        else
            await Assert.That(flat.Unrelieved.SequenceEqual([new(0, 0, 20), new(0, 0, 80)])).IsTrue();
    }

    [Test]
    public async Task Should_read_the_obround_tag_and_clamp_negative_depth_at_the_tangent()
    {
        var relief = JsonSerializer.Deserialize<SheetBendReliefRecord>("""{"$type":"obround","Width":4,"Depth":-1}""")
            ?? throw new InvalidOperationException("The obround is missing.");
        var wire = JsonSerializer.SerializeToElement(relief);
        await Assert.That(wire.GetProperty("$type").GetString()).IsEqualTo("obround");
        var flat = Develop(Bracket(Bend(20, 80) with { EndRelief = relief }));
        var slot = flat.Trims.Where(t => t.Panel == 0).Last();
        var arc = PlanarProfileConverter.ToKernel(slot.Region).Outer.Segments.OfType<ProfileArc>().Single();
        await Assert.That(arc.Radius).IsEqualTo(2).Within(1e-9);
        await Assert.That(arc.Evaluate(.5).DistanceTo(new(82, 4))).IsLessThan(1e-9);
        await Assert.That(slot.Tangent.Start.Y).IsEqualTo(4).Within(1e-9);
    }

    [Test]
    public async Task Should_leave_the_slot_square_when_its_half_width_exhausts_the_length()
    {
        // At this anchor distance the next representable coordinate along the joint is 128 away.
        // A requested width of 65 therefore gives a radius of 64, longer than the 51 mm slot.
        var offset = Math.ScaleB(1, 59);
        var bend = Bend(offset + 256, offset + 512) with
        {
            AngleRadians = 2 * Math.Atan(12),
            EndRelief = new SheetBendReliefRecord.Obround(65, 1),
        };
        var joint = new SheetJointRecord(new(0, new(-offset, 0), new(1, 0)), new(1, new(-offset, 0), new(1, 0)), bend);
        var flat = Develop(new(2, .5, [Panel("base", 1024, 60, 0), Panel("flange", 1024, 20, -20)], [joint]));
        var trims = flat.Trims.Where(t => t.Panel == 0).ToArray();
        await Assert.That(trims.Length).IsEqualTo(2);
        var bounds = PolygonBounds(trims[1].Region);
        await Assert.That(bounds.Min.DistanceTo(new(512, -2))).IsLessThan(1e-9);
        await Assert.That(bounds.Max.DistanceTo(new(640, 49))).IsLessThan(1e-9);
        await Assert.That(flat.Unrelieved.IsEmpty).IsTrue();
    }

    [Test]
    public async Task Should_place_the_flange_and_both_trim_bands_at_the_sharp_bend_deduction()
    {
        var flat = Develop(Bracket(Bend(0, 100)));
        var flange = PolygonBounds(flat.Panels[1]!.Region);
        await Assert.That(flange.Min.X).IsEqualTo(0).Within(1e-9);
        await Assert.That(flange.Max.X).IsEqualTo(100).Within(1e-9);
        await Assert.That(flange.Min.Y).IsEqualTo(8 - Allowance - 20).Within(1e-9);
        await Assert.That(flange.Max.Y).IsEqualTo(8 - Allowance).Within(1e-9);
        var zone = flat.Bends.Single();
        await Assert.That(zone.Joint).IsEqualTo(0);
        var bounds = PolygonBounds(zone.Region);
        await Assert.That(bounds.Max.Y).IsEqualTo(4).Within(1e-9);
        await Assert.That(bounds.Min.Y).IsEqualTo(4 - Allowance).Within(1e-9);
        var area = PlanarProfileConverter.ToKernel(zone.Region).Outer.GetSignedArea().Value;
        await Assert.That(area).IsEqualTo(100 * Allowance).Within(1e-9);
        var baseBand = PolygonBounds(flat.Trims.Single(t => t.Panel == 0).Region);
        await Assert.That(baseBand.Max.Y).IsEqualTo(4).Within(1e-9);
        await Assert.That(baseBand.Min.Y).IsLessThan(0);
        var flangeBand = PolygonBounds(flat.Trims.Single(t => t.Panel == 1).Region);
        await Assert.That(flangeBand.Min.X).IsLessThan(0);
        await Assert.That(flangeBand.Max.X).IsGreaterThan(100);
        await Assert.That(flangeBand.Min.Y).IsEqualTo(4 - Allowance).Within(1e-9);
        await Assert.That(flat.LoopMismatches.IsEmpty).IsTrue();
    }

    [Test]
    public async Task Should_slant_the_zone_between_unequal_tangent_lengths()
    {
        var flat = Develop(Bracket(Bend(5, 95) with { Far = new(0, 95) }));
        var zone = flat.Bends.Single();
        await Assert.That(zone.Near.Start.X).IsEqualTo(5).Within(1e-9);
        await Assert.That(zone.Far.Start.X).IsEqualTo(0).Within(1e-9);
        await Assert.That(zone.Near.End.X).IsEqualTo(95).Within(1e-9);
        await Assert.That(zone.Far.End.X).IsEqualTo(95).Within(1e-9);
        var area = PlanarProfileConverter.ToKernel(zone.Region).Outer.GetSignedArea().Value;
        await Assert.That(area).IsEqualTo(Allowance * (90 + 95) / 2).Within(1e-9);
    }

    [Test]
    [Arguments(false, false, "square")]
    [Arguments(false, true, "square-flipped")]
    [Arguments(true, false, "round")]
    [Arguments(true, true, "round-flipped")]
    public async Task Should_match_pinned_corner_cuts_for_both_joint_directions(bool round, bool flip, string name)
    {
        var flat = Develop(Corner(round, flip));
        var cut = PlanarProfileConverter.ToKernel(flat.Cuts.Single());
        var actual = new List<double> { flat.Cuts.Length };
        AppendRegion(actual, cut);
        await AssertParity(name, actual, 2e-8);

        var halfAllowance = Math.PI * .75;
        var center = new Point2d(96 + halfAllowance, 4 - halfAllowance);
        await Assert.That(cut.Outer.GetSignedArea().Value).IsEqualTo(round ? 16 * Math.PI : 64).Within(1e-9);
        if (round)
        {
            foreach (var arc in cut.Outer.Segments.Cast<ProfileArc>())
            {
                await Assert.That(arc.Center.DistanceTo(center)).IsLessThan(1e-10);
                await Assert.That(arc.Radius).IsEqualTo(4).Within(1e-10);
            }
        }
        else
        {
            var bounds = PolygonBounds(flat.Cuts.Single());
            await Assert.That(bounds.Min.DistanceTo(new(center.X - 4, center.Y - 4))).IsLessThan(1e-5);
            await Assert.That(bounds.Max.DistanceTo(new(center.X + 4, center.Y + 4))).IsLessThan(1e-5);
            foreach (var side in cut.Outer.Segments)
                await Assert.That(side.Start.DistanceTo(center)).IsEqualTo(4 * Math.Sqrt(2)).Within(1e-10);
        }
    }

    [Test]
    public async Task Should_match_pinned_torn_end_and_maintain_clearance_through_the_folded_thickness()
    {
        var sheet = Corner(round: true, flip: false);
        var joint = sheet.Joints[0];
        const double s = .7071067811865475244;
        var bend = (SheetConnectionRecord.Bend)joint.Connection with
        {
            Far = new(0, 98 - .5 * s),
            EndRelief = new SheetBendReliefRecord.Tear(new(-s, 0, s), -100 * s),
        };
        sheet = sheet with { Joints = sheet.Joints.SetItem(0, joint with { Connection = bend }), Corners = [] };
        var flat = Develop(sheet);
        var zone = PlanarProfileConverter.ToKernel(flat.Bends.Single(b => b.Joint == 0).Region);
        var actual = new List<double>();
        AppendRegion(actual, zone);
        await AssertParity("tear", actual, 2e-7);

        var folded = SheetDevelopmentOperations.Fold(sheet, flat, [FrameConverter.ToRecord(Frame3d.Identity)]);
        var shape = folded.Bends[0] ?? throw new InvalidOperationException("The folded bend is missing.");
        var torn = zone.Outer.Segments.OfType<ProfileBezier>().ToArray();
        await Assert.That(torn.Length is >= 1 and <= 3).IsTrue();
        var widest = double.NegativeInfinity;
        foreach (var segment in torn)
        {
            for (var i = 0; i <= 8; i++)
            {
                var p = segment.Evaluate(i / 8d);
                var angle = shape.GetParameters(p).AngleRadians;
                var least = Math.Min(Clearance(shape.Evaluate(p, 0)), Clearance(shape.Evaluate(p, 2)));
                await Assert.That(least).IsEqualTo(.25 * angle / shape.AngleRadians).Within(1e-3);
                widest = Math.Max(widest, least);
            }
        }
        await Assert.That(widest).IsEqualTo(.25).Within(1e-9);

        static double Clearance(Point3d p) => (100 - p.X - p.Y) * s;
    }

    [Test]
    public async Task Should_match_pinned_refusals_when_the_torn_end_cannot_be_fitted()
    {
        var actual = new List<double>();
        foreach (var offset in new[] { 0d, double.NaN })
        {
            var sheet = Bracket(Bend(0, 100) with { EndRelief = new SheetBendReliefRecord.Tear(new(1e-6, 0, 1), offset) });
            var error = await Assert.That(() => SheetDevelopmentOperations.Develop(sheet, Root)).Throws<SheetTornEndException>();
            actual.Add(error?.Joint == 0 && !error.AtStart ? 1 : 0);
        }
        await AssertParity("refusal", actual, 0);
    }

    private static SheetDefinitionRecord Bracket(SheetConnectionRecord.Bend bend)
    {
        var chart = RigidTransform2d.Create(1.1, new(7, -3));
        var flange = chart.Transform(PlanarProfileConverter.ToKernel(SheetLayoutTests.Rectangle(0, -20, 100, 20)));
        return new(2, .5, [Panel("base", 100, 60, 0), new("flange", new SheetPanelSurfaceRecord.Plane(), PlanarProfileConverter.ToRecord(flange))],
            [new(new(0, default, new(1, 0)), new(1, new(7, -3), new(chart.Cosine, chart.Sine)), bend)]);
    }

    private static Bounds2d PolygonBounds(PlanarProfileRegionRecord region) =>
        PlanarProfileConverter.ToKernel(region).Outer.Segments.Cast<ProfileLine>()
            .Aggregate(Bounds2d.Empty, (bounds, side) => bounds.Include(side.Start));

    private static SheetDefinitionRecord Corner(bool round, bool flip)
    {
        var notch = new SheetBendReliefRecord.Notch();
        var north = new SheetJointRecord(new(0, default, new(1, 0)), new(1, default, new(1, 0)),
            Bend(0, 96) with { EndRelief = notch });
        var east = flip
            ? new SheetJointRecord(new(2, new(60, 0), new(-1, 0)), new(0, new(100, 60), new(0, -1)), Bend(0, 56) with { EndRelief = notch })
            : new SheetJointRecord(new(0, new(100, 0), new(0, 1)), new(2, default, new(1, 0)), Bend(4, 60) with { StartRelief = notch });
        return new(2, .5, [Panel("floor", 100, 60, 0), Panel("wall a", 100, 30, -30), Panel("wall b", 60, 30, -30)], [north, east])
        {
            Corners = [new(0, 1, round ? SheetCornerReliefKindRecord.Round : SheetCornerReliefKindRecord.Square, 8)],
        };
    }

    private static SheetConnectionRecord.Bend Bend(double start, double end) =>
        new(Math.PI / 2, 2, true, SheetBendDatumRecord.Sharp, new(start, end), new(start, end)) { TrimSecondTail = true };

    private static SheetPanelRecord Panel(string name, double width, double height, double y) =>
        new(name, new SheetPanelSurfaceRecord.Plane(), SheetLayoutTests.Rectangle(0, y, width, height));

    private static SheetDevelopmentRecord Develop(SheetDefinitionRecord sheet) =>
        RoundTrip(SheetDevelopmentOperations.Develop(RoundTrip(sheet), Root));

    internal static T RoundTrip<T>(T record) =>
        JsonSerializer.Deserialize<T>(JsonSerializer.Serialize(record)) ?? throw new InvalidOperationException("The sheet record did not round trip.");

    internal static void AppendRegion(List<double> row, PlanarProfileRegion region)
    {
        row.AddRange([region.Outer.GetSignedArea().Value, region.Outer.Segments.Length]);
        foreach (var segment in region.Outer.Segments)
        {
            row.Add(segment switch { ProfileLine => 0, ProfileArc => 1, ProfileBezier => 2, _ => -1 });
            foreach (var t in new[] { 0d, .5, 1 })
            {
                var p = segment.Evaluate(t);
                row.AddRange([p.X, p.Y]);
            }
        }
    }

    private static List<double> SlotBandPrefix(double left)
    {
        Point2d[] corners = [new(left, 4), new(left, -2), new(80, -2), new(80, 4)];
        // Three trims. The first belongs to panel 0, joint 0, with its tangent at y = 4.
        var prefix = new List<double> { 3, 0, 0, left, 4, 80, 4, 6 * (80 - left), corners.Length };
        for (var i = 0; i < corners.Length; i++)
        {
            var a = corners[i];
            var b = corners[(i + 1) % corners.Length];
            prefix.AddRange([0, a.X, a.Y, (a.X + b.X) / 2, (a.Y + b.Y) / 2, b.X, b.Y]);
        }
        return prefix;
    }

    private static async Task AssertParity(string name, List<double> actual, double tolerance)
    {
        var expected = (await SolidCoreReference.ReadObservations("geometric_queries", "TEDTOOLKIT_GEOMETRIC_QUERIES_REFERENCE"))[$"sheet-relief-{name}"];
        await Assert.That(actual.Count).IsEqualTo(expected.Length);
        var i = 0;
        if (name == "slot")
        {
            // Only the first base trim changed at 7fce0d9. The saved band began at x = 20.
            // Check both full outlines, then replay the unchanged slot, flange and warnings.
            var historical = SlotBandPrefix(20);
            var current = SlotBandPrefix(20 - BaseDiagonal);
            for (; i < current.Count; i++)
            {
                await Assert.That(expected[i]).IsEqualTo(historical[i]).Within(tolerance).Because($"saved base trim value {i}");
                await Assert.That(actual[i]).IsEqualTo(current[i]).Within(1e-9).Because($"extended base trim value {i}");
            }
        }
        for (; i < actual.Count; i++)
            await Assert.That(actual[i]).IsEqualTo(expected[i]).Within(tolerance).Because($"{name} value {i}");
    }
}
