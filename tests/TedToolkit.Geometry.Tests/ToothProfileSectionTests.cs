// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore/src/teeth/tests/section.rs.

namespace TedToolkit.Geometry.Tests;

internal sealed class ToothProfileSectionTests
{
    [Test]
    public async Task Should_find_nearest_tooth_across_pitches_full_turns_and_ties()
    {
        var pitch = Math.Tau / 8;
        var values = new List<double>();
        foreach (var zero in new[] { 0d, .3 })
            for (var k = 0; k < 8; k++)
            {
                var top = zero + k * pitch;
                foreach (var angle in new[] { top, top + .4 * pitch, top - .4 * pitch, top + Math.Tau, top - Math.Tau })
                    values.Add(ToothProfileSections.FindToothAt(8, zero, angle));
            }
        values.AddRange([ToothProfileSections.FindToothAt(8, 0, pitch / 2), ToothProfileSections.FindToothAt(8, 0, -pitch / 2),
            ToothProfileSections.FindToothAt(0, 0, 1), ToothProfileSections.FindToothAt(8, double.NaN, 0),
            ToothProfileSections.FindToothAt(8, 0, double.PositiveInfinity)]);
        await Match("indices", [.. values]);
    }

    [Test]
    public async Task Should_match_segment_order_turn_and_tooth_top_metadata_for_a_whole_outline()
    {
        var shaft = StraightShaft();
        var loop = shaft.CreateLoop(.25);
        await Match("straight-loop", Describe(loop));
        await Assert.That(new PlanarProfileLoop(loop.Segments).IsClosed(1e-10)).IsTrue();
        await Assert.That(loop.Pieces.Length).IsEqualTo(shaft.ToothPieces.Length * shaft.ToothCount);
        var first = 0;
        foreach (var p in loop.Pieces)
        {
            await Assert.That(p.FirstSegment).IsEqualTo(first);
            first += p.SegmentCount;
        }
        await Assert.That(first).IsEqualTo(loop.Segments.Length);
        var tops = loop.Pieces.Where(piece => piece.IsTop).ToArray();
        await Assert.That(tops.Length).IsEqualTo(shaft.ToothCount);
        await Assert.That(tops[1].MiddleAngleRadians - tops[0].MiddleAngleRadians).IsEqualTo(shaft.PitchAngle).Within(1e-12);
    }

    [Test]
    public async Task Should_split_existing_splines_into_exact_spans_and_keep_their_joint_and_corner_metadata()
    {
        var spline = new ToothSplineCurve(2, [new(4, 0), new(4, 1), new(1, 4), new(0, 4)], [0, 0, 0, .5, 1, 1, 1]);
        var loop = ToothProfileSections.CreateLoop(4, Math.PI / 2,
            [new(new ToothOutlinePiece.Line(new(4, 0), new(4, 0), ToothOutlineRole.Tip)),
                new(new ToothOutlinePiece.Spline(spline, ToothOutlineRole.Flank))], 4, -.2, 1e-6);
        await Match("spline-loop", Describe(loop));
        await Assert.That(new PlanarProfileLoop(loop.Segments).IsClosed(1e-10)).IsTrue();
        for (var i = 0; i < loop.Joints.Length; i++)
        {
            await Assert.That(loop.Segments[i * 2].End).IsEqualTo(loop.Joints[i]);
            await Assert.That(loop.Segments[i * 2 + 1].Start).IsEqualTo(loop.Joints[i]);
            await Assert.That(loop.Pieces[2 * i].SegmentCount).IsEqualTo(0);
            await Assert.That(loop.Pieces[2 * i + 1].CornerAngleRadians.HasValue).IsTrue();
        }
    }

    [Test]
    [Arguments(10)]
    [Arguments(12)]
    [Arguments(17)]
    public async Task Should_lower_high_degree_beziers_with_their_original_endpoints(int degree)
    {
        var high = HighSpline(degree);
        ToothSectionPiece[] tooth = [new(high, ToothOutlineRole.Flank),
            new(new ToothOutlinePiece.Line(new(10, 10), default, ToothOutlineRole.Root))];
        var loop = ToothProfileSections.CreateLoop(1, Math.Tau, tooth, 20, 0, 1e-6);
        await Match($"high-{degree}", Describe(loop));
        await Assert.That(new PlanarProfileLoop(loop.Segments).IsClosed(1e-12)).IsTrue();
        await CheckDeviation(high, loop.Segments.Take(loop.Pieces[0].SegmentCount), 1e-6);
    }

    [Test]
    public async Task Should_subdivide_when_one_reduced_piece_exceeds_the_distance_bound()
    {
        var high = HighSpline(10, 4);
        var loop = ToothProfileSections.CreateLoop(1, Math.Tau, [new(high, ToothOutlineRole.Flank)], 20, 0, 1e-6);
        await Match("split", Describe(loop));
        await Assert.That(loop.Segments.Length).IsGreaterThan(1);
        await CheckDeviation(high, loop.Segments, 1e-6);
        for (var i = 0; i < loop.Joints.Length; i++)
        {
            await Assert.That(loop.Segments[i].End).IsEqualTo(loop.Joints[i]);
            await Assert.That(loop.Segments[i + 1].Start).IsEqualTo(loop.Joints[i]);
        }
    }

    [Test]
    public async Task Should_close_straight_tooth_spaces_with_exact_floor_arcs_and_a_located_cutter_axis()
    {
        var shaft = StraightShaft();
        var reach = shaft.MaximumRadius + .5;
        var space = shaft.GetSpaceSection(0, reach);
        var cutter = space.CreateCutterSection(shaft.MinimumRadius, 5, reach, shaft.Tolerance)!;
        var radial = space.CreateRadialSection(reach, shaft.Tolerance);
        await Match("straight-cutter", Describe(cutter));
        await Match("straight-region", Describe(radial));
        await Assert.That(new PlanarProfileLoop(cutter.Segments).IsClosed(1e-10)).IsTrue();
        await Assert.That(new PlanarProfileLoop(radial.Segments).IsClosed(1e-10)).IsTrue();
        var floorCount = cutter.FloorSpans.Sum();
        await Assert.That(radial.Segments.Take(floorCount).SequenceEqual(cutter.Segments.Take(floorCount))).IsTrue();
        await Assert.That(cutter.Segments.Take(floorCount).Count(piece => piece is ProfileArc))
            .IsEqualTo(space.Floor.Count(piece => piece is ToothOutlinePiece.Arc));
        await Assert.That(cutter.LocalBefore.Y + cutter.LocalAfter.Y).IsEqualTo(0).Within(1e-10);
        await Assert.That(cutter.AxisOrigin.OffsetFrom(default).Dot(cutter.AxisDirection)).IsEqualTo(0).Within(1e-10);
    }

    [Test]
    public async Task Should_preserve_bezier_floor_joints_in_both_closures_and_omit_zero_length_geometry()
    {
        var before = new Point2d(4, -2);
        var after = new Point2d(4, 2);
        var spline = new BSplineCurve2d(2, [after, new(3, 2), new(3, -2), before], [0, 0, 0, .5, 1, 1, 1]);
        ToothSectionPiece[] floor = [new(new ToothOutlinePiece.Line(after, after, ToothOutlineRole.Tip)), new(spline, ToothOutlineRole.Flank)];
        var cutter = ToothProfileSections.CreateCutterSection(floor, before, after, 3, 2, 6, 1e-6)!;
        var radial = ToothProfileSections.CreateRadialSection(floor, before, after, 6, 1e-6);
        await Match("spline-cutter", Describe(cutter));
        await Match("spline-region", Describe(radial));
        await Assert.That(radial.FloorSpans.SequenceEqual([0, 2])).IsTrue();
        await Assert.That(radial.Joints.Single()).IsEqualTo(cutter.Joints.Single());
        await Assert.That(new PlanarProfileLoop(cutter.Segments).IsClosed(1e-10)).IsTrue();
        await Assert.That(new PlanarProfileLoop(radial.Segments).IsClosed(1e-10)).IsTrue();
    }

    [Test]
    public async Task Should_use_a_radial_region_when_the_space_reaches_the_cutter_width_limit()
    {
        var before = At(10, -Math.PI / 2 - .6);
        var after = At(10, Math.PI / 2 + .6);
        ToothSectionPiece[] floor = [new(new ToothOutlinePiece.Arc(default, 10, Math.PI / 2 + .6, -(Math.PI + 1.2), ToothOutlineRole.Root))];
        var far = ToothProfileSections.CreateCutterSection(floor, before, after, 8, 5, 11, 1e-3);
        var limit = ToothProfileSections.CutterWidthLimitRadians;
        var boundary = ToothProfileSections.CreateCutterSection([], At(10, 0), At(10, limit), 8, 5, 11, 1e-3);
        var narrow = ToothProfileSections.CreateCutterSection([], At(10, 0), At(10, limit - .001), 8, 5, 11, 1e-3);
        await Match("widths", [Flag(far is null), Flag(boundary is null), Flag(narrow is not null)]);
        var wide = ToothProfileSections.CreateRadialSection(floor, before, after, 11, 1e-3);
        await Match("wide-region", Describe(wide));
        await Assert.That(new PlanarProfileLoop(wide.Segments).IsClosed(1e-10)).IsTrue();
        var full = ToothProfileSections.CreateRadialSection([], At(10, .1), At(10, .05), 12, 1e-3);
        await Match("near-full", Describe(full));
        await Assert.That(((ProfileArc)full.Segments[1]).SweepRadians).IsEqualTo(Math.Tau - .05).Within(1e-12);
    }

    [Test]
    public async Task Should_refuse_invalid_profiles_and_corners_with_typed_reasons()
    {
        await Match("profile-refusals", Enumerable.Repeat(1d, 8).ToArray());
        await Assert.That(() => ToothProfileSections.CreateLoop(0, 1, [], 1, 0, 1e-3)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => ToothProfileSections.CreateLoop(2_001, 1, [], 1, 0, 1e-3)).Throws<ArgumentOutOfRangeException>();
        await Refuses(() => ToothProfileSections.CreateLoop(4, Math.PI / 2,
            [new(new ToothOutlinePiece.Polyline([new(1, 0), new(0, 1)], ToothOutlineRole.Flank))], 1, 0, 1e-3), ToothSectionRefusal.CurveNotFitted);
        await Refuses(() => ToothProfileSections.CreateLoop(4, Math.PI / 2, [default], 1, 0, 1e-3), ToothSectionRefusal.InvalidSpline);
        await Refuses(() => ToothProfileSections.CreateLoop(1, Math.Tau, [new(HighSpline(17), ToothOutlineRole.Flank)], 20, 0, 1e-14),
            ToothSectionRefusal.ToleranceTooFine);
        await Assert.That(() => ToothProfileSections.CreateRadialSection([], new(0, -10), new(10, 0), 9, 1e-3)).Throws<ArgumentOutOfRangeException>();
        await Refuses(() => ToothProfileSections.CreateRadialSection([], new(2, 0), new(3, 0), 11, 1e-3), ToothSectionRefusal.CoincidentCornerAngles);
        await Refuses(() => ToothProfileSections.CreateCutterSection([], new(0, -10), new(double.NaN, 0), 8, 5, 11, 1e-3),
            ToothSectionRefusal.NonfiniteCorner);
    }

    [Test]
    [Arguments("shaft")]
    [Arguments("bore")]
    [Arguments("neck")]
    [Arguments("shoulder")]
    [Arguments("unreached-neck")]
    public async Task Should_match_end_chamfer_sections_for_shafts_bores_and_steps(string key)
    {
        var plain = new EndChamfer(10, 1, 1, 0);
        const ToothMaterialSide shaft = ToothMaterialSide.Inside;
        const ToothMaterialSide bore = ToothMaterialSide.Outside;
        var (chamfer, margin, side) = key switch
        {
            "shoulder" => (new EndChamfer(10, 1.2, .6, .4, 10.5), .17, bore),
            "neck" => (plain with { FlushRadius = 9.5 }, .1, shaft),
            "unreached-neck" => (plain with { FlushRadius = 7, BeyondFaceEnd = .2 }, .1, shaft),
            "bore" => (plain, .1, bore),
            _ => (plain, .1, shaft),
        };
        await Assert.That(chamfer.TryCreateSection(margin, side, out var section, out var reason)).IsTrue();
        await Assert.That(reason).IsEqualTo(EndChamferRefusal.None);
        var corners = section!.Corners;
        await Match(key, [section.SlopeIndex, corners.Length, .. corners.SelectMany(Coordinates)]);
        var signedArea = 0d;
        for (var i = 0; i < corners.Length; i++)
            signedArea += corners[i].OffsetFrom(default).Cross(corners[(i + 1) % corners.Length].OffsetFrom(default));
        await Assert.That(signedArea).IsGreaterThan(0);
        var slope = corners[(section.SlopeIndex + 1) % corners.Length].OffsetFrom(corners[section.SlopeIndex]);
        await Assert.That(Math.Abs(slope.Y / slope.X)).IsEqualTo(chamfer.AxialSetback / chamfer.RadialSetback).Within(1e-12);
    }

    [Test]
    public async Task Should_refuse_empty_chamfer_sections_and_place_valid_sections_through_the_axis()
    {
        var plain = new EndChamfer(10, 1, 1, 0);
        (EndChamfer Input, double Margin, EndChamferRefusal Reason)[] invalid =
            [(plain with { FlushRadius = 10.5 }, .1, EndChamferRefusal.NoCorner),
            (plain with { RadialSetback = double.NaN }, .1, EndChamferRefusal.Nonfinite),
            (plain with { AxialSetback = 0 }, .1, EndChamferRefusal.NoSize),
            (plain with { RadialSetback = 10.5 }, .1, EndChamferRefusal.ReachesAxis), (plain, double.PositiveInfinity, EndChamferRefusal.Nonfinite)];
        var flags = new List<double>();
        foreach (var (input, margin, expected) in invalid)
        {
            var accepted = input.TryCreateSection(margin, ToothMaterialSide.Inside, out var section, out var reason);
            flags.Add(Flag(!accepted && section is null && reason == expected));
        }
        await Match("chamfer-refusals", [.. flags]);
        await Assert.That(Frame3d.TryCreate(new(1, 2, 3), new(0, 1, 0), new(0, 0, 1), out var end)).IsTrue();
        var first = EndChamfer.GetSectionPlacement(end, -1, Math.PI / 2);
        var second = EndChamfer.GetSectionPlacement(end, 2.5, -.7);
        await Match("placement", [.. Describe(first), .. Describe(second)]);
        await Assert.That(second.XAxis.Dot(second.YAxis)).IsEqualTo(0).Within(1e-12);
        await Assert.That(second.YAxis.Length).IsEqualTo(2.5).Within(1e-12);
    }

    private static ToothOutline StraightShaft() => new StraightSplineShaftProfile(6, 28, 23, 6, .3, ToothTipFinish.Chamfer(.3)).CreateOutline(1e-3);

    private static Point2d At(double radius, double angle) => new(radius * Math.Cos(angle), radius * Math.Sin(angle));

    private static BSplineCurve2d HighSpline(int degree, double bump = 0)
    {
        var controls = Enumerable.Range(0, degree + 1).Select(i =>
        {
            var x = 10d * i / degree;
            return new Point2d(x, x * x / 10 + (i == degree / 2 ? bump : 0));
        }).ToArray();
        var knots = new double[2 * (degree + 1)];
        knots.AsSpan(degree + 1).Fill(1);
        return new(degree, controls, knots);
    }

    private static async Task CheckDeviation(BSplineCurve2d source, IEnumerable<PlanarProfileSegment> segments, double tolerance)
    {
        foreach (var piece in segments)
        {
            await Assert.That(((ProfileBezier)piece).Controls.Length).IsEqualTo(10);
            for (var i = 0; i <= 16; i++)
            {
                var sample = piece.Evaluate(i / 16d);
                // The source X coordinate is linear in its parameter, including after subdivision.
                await Assert.That(sample.DistanceTo(source.Evaluate(sample.X / 10))).IsLessThanOrEqualTo(tolerance);
            }
        }
    }

    private static double[] Describe(ToothProfileLoop loop) => [loop.Segments.Length, loop.Pieces.Length, loop.Joints.Length,
        .. loop.Pieces.SelectMany(Describe), .. loop.Joints.SelectMany(Coordinates), .. loop.Segments.SelectMany(Describe)];

    private static double[] Describe(ToothProfileLoopPiece p) => [Flag(p.IsTop), Role(p.Role), p.MiddleAngleRadians,
        Flag(p.CornerAngleRadians.HasValue), p.CornerAngleRadians ?? 0, p.FirstSegment, p.SegmentCount];

    private static double[] Describe(ToothCutterSection c) => [c.MiddleAngleRadians, .. Coordinates(c.LocalBefore), .. Coordinates(c.LocalAfter),
        .. Coordinates(c.AxisOrigin), c.AxisDirection.X, c.AxisDirection.Y, c.FloorSpans.Length, c.Joints.Length, c.Segments.Length,
        .. c.FloorSpans.Select(i => (double)i), .. c.Joints.SelectMany(Coordinates), .. c.Segments.SelectMany(Describe)];

    private static double[] Describe(ToothRadialSection s) => [s.FloorSpans.Length, s.Joints.Length, s.Segments.Length,
        .. s.FloorSpans.Select(i => (double)i), .. s.Joints.SelectMany(Coordinates), .. s.Segments.SelectMany(Describe)];

    private static double[] Describe(PlanarProfileSegment s) => s switch
    {
        ProfileLine line => [0, .. Coordinates(line.Start), .. Coordinates(line.End)],
        ProfileArc arc => [1, .. Coordinates(arc.Center), arc.Radius, arc.StartAngleRadians, arc.SweepRadians],
        ProfileConic conic => [2, conic.Weight, .. Coordinates(conic.First), .. Coordinates(conic.Apex), .. Coordinates(conic.Last)],
        ProfileBezier bezier => [3, bezier.Controls.Length, .. bezier.Controls.SelectMany(Coordinates)],
        _ => throw new InvalidOperationException("Unexpected profile segment."),
    };

    private static double[] Describe(Transform3d placement) => [placement.Origin.X, placement.Origin.Y, placement.Origin.Z,
        placement.XAxis.X, placement.XAxis.Y, placement.XAxis.Z, placement.YAxis.X, placement.YAxis.Y, placement.YAxis.Z];

    private static double Role(ToothOutlineRole role) => role switch
    {
        ToothOutlineRole.Flank => 0,
        ToothOutlineRole.Tip => 1,
        ToothOutlineRole.Root => 2,
        _ => 3,
    };

    private static double[] Coordinates(Point2d point) => [point.X, point.Y];
    private static double Flag(bool value) => value ? 1 : 0;

    private static async Task Refuses(Action action, ToothSectionRefusal reason)
    {
        var error = await Assert.That(action).Throws<ToothSectionException>();
        await Assert.That(error?.Reason).IsEqualTo(reason);
    }

    private static async Task Match(string key, double[] actual)
    {
        var expected = await SolidCoreReference.ReadObservations("tooth_sections", "TEDTOOLKIT_TOOTH_SECTIONS_REFERENCE");
        await SplineSpaceTests.Match(actual, expected[key], key);
    }
}
