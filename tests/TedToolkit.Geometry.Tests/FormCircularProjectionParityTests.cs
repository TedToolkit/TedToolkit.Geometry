// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-forms/src/form_symmetry/tests.rs for repeated cages on authored quads.

namespace TedToolkit.Geometry.Tests;

internal sealed class FormCircularProjectionParityTests
{
    private static readonly Vector3d Up = new(0, 0, 1);

    [Test]
    public async Task Should_restore_the_pulled_column_from_a_kept_sector_or_share_the_pull_by_eighths()
    {
        var tube = Tube();
        var controls = tube.Controls.ToArray();
        var pull = new Vector3d(9, 3, 2);
        for (var i = 0; i < controls.Length; i += 8)
            controls[i] = controls[i].Along(pull, 1);
        var damaged = new FormControlCage3d(controls, tube.Faces);
        var made = Repeat(damaged, 8, 2);
        await Match(made.Cage, tube);
        await Assert.That(made.Cage.Controls[2]).IsEqualTo(tube.Controls[2]);
        await Assert.That(made.Kept.Count(x => x)).IsEqualTo(6);
        var report = made.Report;
        await Assert.That((report.Groups, report.Fixed, report.Moved, report.Mismatched)).IsEqualTo((6, 0, 6, 12));
        await Assert.That(report.LargestMove).IsEqualTo(Math.Sqrt(94)).Within(1e-12);
        await Assert.That(report.Deviation).IsEqualTo(Math.Sqrt(94)).Within(1e-12);
        for (var i = 0; i < controls.Length; i++)
            await Assert.That(made.Symmetry.Partners[i]).IsEqualTo(i % 8 == 7 ? i - 7 : i + 1);
        await Assert.That(made.Symmetry.TryConstrain([new(0, new(22, 0, 4))], out var copies)).IsTrue();
        await Assert.That(copies.Length).IsEqualTo(8);
        await Near(copies[2].Position, new(0, 22, 4));

        var average = Repeat(damaged, 8);
        await Assert.That(average.Kept.All(x => x)).IsTrue();
        await Near(average.Cage.Controls[0], tube.Controls[0].Along(pull, 1d / 8));
        await Assert.That(average.Report.Moved).IsEqualTo(48);
        await Assert.That(average.Report.Mismatched).IsEqualTo(12);
        var quiet = Repeat(damaged, 8, 2, tolerance: 10);
        await Match(quiet.Cage, tube);
        await Assert.That((quiet.Report.Moved, quiet.Report.Mismatched)).IsEqualTo((0, 0));
        await Assert.That(quiet.Report.Deviation).IsEqualTo(report.Deviation);
        await Assert.That(damaged.Controls.SequenceEqual(controls)).IsTrue();
    }

    [Test]
    public async Task Should_distinguish_positions_from_layout_when_naming_the_other_sector_counts()
    {
        var tube = Tube();
        foreach (var n in new[] { 2, 4, 8 })
        {
            var made = Repeat(tube, n);
            await Assert.That(made.Report.Groups).IsEqualTo(48 / n);
            await Assert.That(made.Report.Mismatched).IsEqualTo(0);
        }
        foreach (var n in new[] { 3, 5, 6, 12, 16, 24 })
            await Fits(tube, n, [2, 4, 8]);

        // A half turn fails on where the controls lie. Its multiple, four,
        // must still be tried. Rotating back gives the mean (9, -3.5, 0).
        var quad = new FormControlCage3d([new(9, -5, 0), new(-12, 16, 0), new(-15, 8, 0), new(-13, 4, 0)],
            [new(0, 1, 2, 3)]);
        await Fits(quad, 2, [4]);
        await Fits(quad, 3, [4]);
        var square = Repeat(quad, 4);
        await Near(square.Cage.Controls[0], new(9, -3.5, 0));
        await Near(square.Cage.Controls[1], new(3.5, 9, 0));
        await Near(square.Cage.Controls[2], new(-9, 3.5, 0));
        await Near(square.Cage.Controls[3], new(-3.5, -9, 0));
    }

    [Test]
    public async Task Should_keep_one_sector_along_the_edges_with_the_forward_half_sector_tie()
    {
        var rings = Rings(10, 20);
        var points = rings.Controls.ToArray();
        points[9] = points[9].Along(points[9].OffsetFrom(default), .25);
        var repeated = Repeat(new(points, rings.Faces), 4, 8);
        await Assert.That(repeated.Kept[9]).IsTrue();
        await Assert.That(repeated.Kept[15]).IsFalse();
        for (var i = 0; i < points.Length; i++)
            await Assert.That(repeated.Cage.Controls[i].OffsetFrom(default).Length)
                .IsEqualTo(i < 8 ? 10d : i % 2 == 1 ? 25d : 20d).Within(1e-10);

        points = rings.Controls.ToArray();
        points[10] = new(26, 1e-11, 0);
        foreach (var chosen in new[] { 8, 10 })
        {
            var made = Repeat(new(points, rings.Faces), 4, chosen);
            await Assert.That(made.Cage.Controls[chosen]).IsEqualTo(points[chosen]);
            await Assert.That(made.Kept[chosen]).IsTrue();
            await Assert.That(made.Kept[18 - chosen]).IsFalse();
        }
    }

    [Test]
    public async Task Should_separate_shells_that_turn_onto_each_other_and_guard_against_axis_piercing()
    {
        var pieces = Sheets(5);
        var halves = Repeat(pieces, 2, 0);
        await Assert.That(halves.Symmetry.Partners.SequenceEqual([6, 7, 4, 5, 2, 3, 0, 1])).IsTrue();
        await Match(halves.Cage, Sheets(5, 0));
        await Assert.That(halves.Report.Moved).IsEqualTo(4);
        foreach (var kept in new int?[] { null, 0, 4 })
            await Deny(Sheets(1), 2, FormCircularProjectionStatus.Folded, kept);

        static FormControlCage3d Sheets(double x, double z = .1) =>
            new([.. Panel(x, 0), .. Panel(-x, z)], [new(0, 1, 2, 3), new(4, 5, 6, 7)]);
        static Point3d[] Panel(double x, double z) =>
            [new(x - 4, -4, z), new(x + 4, -4, z), new(x + 4, 4, z), new(x - 4, 4, z)];
    }

    [Test]
    public async Task Should_repair_a_cancelled_ring_from_an_already_placed_neighbour_or_name_the_stranded_group()
    {
        var original = Rings(10, 20);
        var from = original.Controls.ToArray();
        from[0] = default;
        var broken = new FormControlCage3d(from, original.Faces);
        foreach (var keep in new[] { 8, 9, 12 })
            await Match(Repeat(broken, 8, keep).Cage, original);
        await Deny(broken, 8, FormCircularProjectionStatus.NoSector, 0);

        // The six controls around the axis in this cage have only the two
        // fixed poles as neighbours. They supply no transverse placement.
        var faces = Enumerable.Range(0, 6).Select(k => new CageQuad(0, k + 2, 1, 2 + (k + 1) % 6)).ToArray();
        Point3d[] melon = [new(0, 0, 5), new(0, 0, -5), new(5, 0, 0), new(17, 10, 0), new(-17, 10, 0),
            new(5, 0, 1), new(-17, -10, 0), new(17, -10, 0)];
        var why = await Deny(new(melon, faces), 2, FormCircularProjectionStatus.OnAxis);
        await Assert.That(why.UnplacedGroups).IsEqualTo(1);
        melon[5] = new(-5, 0, 0);
        var complete = Repeat(new(melon, faces), 2);
        await Assert.That(complete.Report.Fixed).IsEqualTo(2);
        await Assert.That(complete.Symmetry.Partners.SequenceEqual([0, 1, 5, 6, 7, 2, 3, 4])).IsTrue();
        await Deny(new(melon, faces), 2, FormCircularProjectionStatus.NoSector, 0);
    }

    [Test]
    public async Task Should_preserve_the_kept_column_on_an_offset_axis_and_refuse_the_one_that_crosses_it()
    {
        var source = Rings(10, 20);
        var offset = new Point3d(12, 0, 0);
        var kept = Repeat(source, 8, 12, offset);
        var expected = Rings(22, 32);
        for (var i = 0; i < source.Controls.Length; i++)
            await Near(kept.Cage.Controls[i], expected.Controls[i] with { X = expected.Controls[i].X + 12 });
        await Deny(source, 8, FormCircularProjectionStatus.Folded, 8, offset);
        var mean = Repeat(source, 8, null, offset);
        for (var i = 0; i < source.Controls.Length; i++)
            await Near(mean.Cage.Controls[i], source.Controls[i] with { X = source.Controls[i].X + 12 });
    }

    [Test]
    public async Task Should_count_the_hub_drift_and_keep_small_orbits_despite_a_coarser_report_tolerance()
    {
        var source = Rings(.5, 10, 20);
        var points = source.Controls.ToArray();
        for (var i = 0; i < 8; i++)
        {
            var p = points[i];
            var k = i % 2 == 0 ? .6 : -.6;
            points[i] = new(p.X - p.Y * k, p.Y + p.X * k, p.Z);
        }
        var made = Repeat(new(points, source.Faces), 8, tolerance: .01);
        await Assert.That((made.Report.Fixed, made.Report.Mismatched)).IsEqualTo((0, 8));
        await Match(made.Cage, source);
        var tiny = Repeat(Rings(.005, 10), 8, tolerance: .01);
        await Assert.That((tiny.Report.Fixed, tiny.Report.Mismatched)).IsEqualTo((0, 0));
    }

    [Test]
    public async Task Should_hold_the_axis_and_fold_refusals_ahead_of_placement_and_report_counts()
    {
        var cube = Primitive(FormCagePrimitive.Box, new(new(20, 20, 20), (1, 1, 1)));
        await Deny(cube, 3, FormCircularProjectionStatus.NoControl, cube.Controls.Length);
        await Deny(cube, 3, FormCircularProjectionStatus.NoControl, -1);
        await Deny(cube, 4, FormCircularProjectionStatus.AxisMisses, null, new(100, 0, 0));
        await Deny(cube, 1, FormCircularProjectionStatus.InvalidInput);
        foreach (var tolerance in new[] { double.NaN, -.1, 10.1 })
            await Assert.That(FormCircularSymmetry3d.Project(cube, default, Up, 4, out _, out _, tolerance: tolerance))
                .IsEqualTo(FormCircularProjectionStatus.InvalidInput);

        var dragged = cube.Controls.ToArray();
        var id = Array.IndexOf(dragged, new Point3d(10, -10, 10));
        dragged[id] = new(10, 12, 10);
        var verdict = FormCircularSymmetry3d.Project(new(dragged, cube.Faces), default, new(1, 0, 0), 2, out _, out _, id);
        await Assert.That(verdict).IsEqualTo(FormCircularProjectionStatus.Folded);
        var slender = Primitive(FormCagePrimitive.Box, new(new(20, 4, 2), (1, 1, 1)));
        await Match(Repeat(slender, 2).Cage, slender);
    }

    [Test]
    public async Task Should_exhaust_only_the_optional_sector_survey_on_the_large_tube()
    {
        var ring = Primitive(FormCagePrimitive.Torus, new(new(40, 40, 30), (4, 4, 1), 20, 7));
        await Assert.That(ring.Controls.Length).IsEqualTo(256);
        await Fits(ring, 3, [2, 4, 8, 16]);
        var many = Primitive(FormCagePrimitive.Tube, new(new(40, 40, 30), (16, 16, 16), 20, 12));
        await Assert.That(many.Controls.Length).IsEqualTo(2176);
        var refusal = await Deny(many, 3, FormCircularProjectionStatus.NotRepeated);
        await Assert.That(refusal.FittingSectors.HasValue).IsFalse();
    }

    private static FormControlCage3d Tube() => Primitive(FormCagePrimitive.Tube, new(new(40, 40, 30), (2, 2, 1), 20, 12));

    private static FormControlCage3d Primitive(FormCagePrimitive type, FormCageOptions options)
    {
        if (!FormControlCage3d.TryCreatePrimitive(type, options, out var result))
            throw new InvalidOperationException("Could not construct the specified source cage.");
        return result;
    }

    private static FormControlCage3d Rings(params double[] radii)
    {
        var controls = new List<Point3d>();
        var faces = new List<CageQuad>();
        for (var row = 0; row < radii.Length; row++)
            for (var k = 0; k < 8; k++)
            {
                var angle = Math.Tau * k / 8;
                controls.Add(new(radii[row] * Math.Cos(angle), radii[row] * Math.Sin(angle), 0));
                if (row == 0)
                    continue;
                var inner = 8 * (row - 1);
                var outer = 8 * row;
                var next = (k + 1) % 8;
                faces.Add(new(inner + k, outer + k, outer + next, inner + next));
            }
        return new(controls.ToArray(), faces.ToArray());
    }

    private static FormCircularProjection3d Repeat(FormControlCage3d cage, int sectors, int? keep = null,
        Point3d origin = default, double tolerance = 1e-6)
    {
        var status = FormCircularSymmetry3d.Project(cage, origin, Up, sectors, out var projection, out _, keep, tolerance);
        if (status != FormCircularProjectionStatus.Success || projection is null)
            throw new InvalidOperationException($"Projection failed with {status}.");
        return projection;
    }

    private static async Task<FormCircularRefusal> Deny(FormControlCage3d cage, int sectors,
        FormCircularProjectionStatus expected, int? keep = null, Point3d origin = default)
    {
        var status = FormCircularSymmetry3d.Project(cage, origin, Up, sectors, out var made, out var why, keep);
        await Assert.That(status).IsEqualTo(expected);
        await Assert.That(made).IsNull();
        return why;
    }

    private static async Task Fits(FormControlCage3d cage, int requested, int[] expected)
    {
        var refusal = await Deny(cage, requested, FormCircularProjectionStatus.NotRepeated);
        await Assert.That(refusal.FittingSectors is { } fits && fits.SequenceEqual(expected)).IsTrue();
    }

    private static async Task Match(FormControlCage3d actual, FormControlCage3d expected)
    {
        await Assert.That(actual.Faces.SequenceEqual(expected.Faces)).IsTrue();
        await Assert.That(actual.Controls.Length).IsEqualTo(expected.Controls.Length);
        for (var i = 0; i < expected.Controls.Length; i++)
            await Near(actual.Controls[i], expected.Controls[i]);
    }

    private static async Task Near(Point3d actual, Point3d expected) =>
        await Assert.That(actual.OffsetFrom(expected).Length).IsLessThan(1e-9);
}
