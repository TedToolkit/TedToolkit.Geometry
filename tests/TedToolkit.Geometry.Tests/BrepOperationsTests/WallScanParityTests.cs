// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays solidcore-ops/src/wall_scan_tests.rs at 374713f0 against the public record operation.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Ops.WallVerdict;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class WallScanParityTests
{
    [Test]
    public async Task Taper_limit_is_a_fourteen_percent_slope()
    {
        await Assert.That(Math.Abs(WallScan.TaperCosine - 1 / Math.Sqrt(1 + .14 * .14))).IsLessThan(1e-15);
    }

    [Test]
    [Arguments(.08, Flat, true, 20d)]
    [Arguments(.20, Behind, false, 0d)]
    public async Task A_tapered_flange_is_flat_with_taper(double slope, WallVerdict expected, bool taper, double thickness)
    {
        var plate = Box(new(-50, -50, 0), 100, 100, 40);
        var length = Math.Sqrt(1 + slope * slope);
        var (c, s) = (1 / length, slope / length);
        var cutter = Box(new(-300, -300, 0), 600, 600, 600)
            .Transform(new(new(0, 0, 20), new(c, 0, s), new(0, 1, 0), new Vector3d(-s, 0, c)));
        var record = BrepConverter.ToRecordWithRadialUses(Brep.Boolean(plate, cutter, BrepBooleanOperation.Difference));
        var scan = Scan(record, Bottom(record) with { Points = [default] });
        await Assert.That(scan.Points.Single()).IsEqualTo(expected);
        await Assert.That(scan.Taper).IsEqualTo(taper);
        await Assert.That(Math.Abs(scan.Thickness - thickness)).IsLessThan(1e-6);
    }

    [Test]
    public async Task An_i_section_flange_is_behind_over_the_web_and_flat_beside_it()
    {
        var record = ISection();
        var query = Bottom(record, 50);
        var scan = Scan(record, query with { Points = [default, new(50, 0), new(120, 0)] });
        await Assert.That(scan.Points.SequenceEqual([Behind, Flat, Off])).IsTrue();
        await Assert.That(Math.Abs(scan.Thickness - 12)).IsLessThan(1e-6);
        await Assert.That(scan.Tube || scan.Taper).IsFalse();

        // a_query_only_over_the_web_still_reads_behind uses no other sample to locate the back plane.
        var web = Scan(record, query with { Points = [default] });
        await Assert.That(web.Points.Single()).IsEqualTo(Behind);
        await Assert.That(Math.Abs(web.Thickness - 12)).IsLessThan(1e-6);

        // between_an_i_sections_flanges_is_open_not_a_tube exits through the near flange alone.
        var side = Scan(record, query with { Points = [new(50, 0)] });
        await Assert.That(side.Points.Single()).IsEqualTo(Flat);
        await Assert.That(side.Tube).IsFalse();
        await Assert.That(Math.Abs(side.Thickness - 12)).IsLessThan(1e-6);
        await Assert.That(Math.Abs(side.Exits.Single() - 12)).IsLessThan(1e-6);
    }

    [Test]
    public async Task An_i_section_web_has_root_radii_and_flanges()
    {
        var record = ISection(height: 400);
        var face = BrepOperations.FindFaceHits(record, new(10, 0, 200), new(-1, 0, 0))[0].Face;
        var scan = Scan(record, Query(face) with
        {
            Origin = new(4, 0, 200), X = new(0, -1, 0), Y = new(0, 0, 1),
            Points = [new(0, 170), new(0, 182), new(0, 195)],
        });
        await Assert.That(scan.Points.SequenceEqual([Flat, RootRadius, Proud])).IsTrue();
        await Assert.That(Math.Abs(scan.Thickness - 8)).IsLessThan(1e-6);
    }

    [Test]
    public async Task Both_flange_toes_as_one_face_are_flat_and_off_between()
    {
        var record = ISection(width: 300, height: 300, flange: 10);
        var low = BrepOperations.FindFaceHits(record, new(151, 0, 5), new(-1, 0, 0))[0].Face;
        var high = BrepOperations.FindFaceHits(record, new(151, 0, 295), new(-1, 0, 0))[0].Face;
        await Assert.That(low).IsNotEqualTo(high);
        var query = Query(high) with
        {
            Origin = new(150, 0, 150), X = new(0, 0, 1),
            Points = [new(-145, 0), new(145, 0), default],
        };
        var one = Scan(record, query);
        await Assert.That(one.Points.SequenceEqual([Off, Flat, Off])).IsTrue();
        var both = Scan(record, query with { Faces = [high, low] });
        await Assert.That(both.Points.SequenceEqual([Flat, Flat, Off])).IsTrue();
        await Assert.That(Math.Abs(both.Thickness - 300)).IsLessThan(1e-6);
        await Assert.That(Math.Abs(both.Exits[0] - 300)).IsLessThan(1e-6);
        await Assert.That(Math.Abs(both.Exits[1] - 300)).IsLessThan(1e-6);
    }

    [Test]
    public async Task Scan_line_runs_change_where_the_verdict_does()
    {
        var record = ISection();
        var scan = Scan(record, Bottom(record, 50) with { Lines = [(new(-150, 0), new(150, 0))] });
        var runs = scan.Lines.Single();
        await Assert.That(runs.Select(r => r.Verdict).SequenceEqual([Off, Flat, Behind, Flat, Off])).IsTrue();
        await Assert.That(runs[0].From).IsEqualTo(0d);
        // The tangent edges at ±14 include the edge's own band, up to the minimum run length.
        var zone = record.Tolerance ?? Brep.DefaultTolerance;
        foreach (var (index, x, zones) in new[] { (1, -100d, 2), (2, -14d, 10), (3, 14d, 10), (4, 100d, 2) })
            await Assert.That(-150 + 300 * runs[index].From).IsEqualTo(x).Within(WallScan.LineTolerance + zones * zone);
    }

    [Test]
    public async Task A_channel_webs_scan_lines_cost_few_rays()
    {
        var record = Section([
            new ProfileLine(new(0, -100), new(75, -100)),
            new ProfileLine(new(75, -100), new(75, -88)),
            new ProfileLine(new(75, -88), new(16, -88)),
            new ProfileArc(new(16, -80), 8, -Math.PI / 2, -Math.PI / 2),
            new ProfileLine(new(8, -80), new(8, 80)),
            new ProfileArc(new(16, 80), 8, Math.PI, -Math.PI / 2),
            new ProfileLine(new(16, 88), new(75, 88)),
            new ProfileLine(new(75, 88), new(75, 100)),
            new ProfileLine(new(75, 100), new(0, 100)),
            new ProfileLine(new(0, 100), new(0, -100)),
        ]);
        var face = BrepOperations.FindFaceHits(record, new(20, 0, 0), new(-1, 0, 0))[0].Face;
        var scan = Scan(record, Query(face) with
        {
            Origin = new(8, 0, 0), X = new(0, 0, 1), Front = 170,
            Lines = Enumerable.Range(0, 10).Select(i => -60 + 2 * i)
                .Select(y => (new Point2d(-115, y), new Point2d(115, y))).ToArray(),
        });
        await Assert.That(scan.Lines.Length).IsEqualTo(10);
        foreach (var runs in scan.Lines)
        {
            await Assert.That(runs.Select(r => r.Verdict)
                .SequenceEqual([Off, Proud, RootRadius, Flat, RootRadius, Proud, Off])).IsTrue();
            foreach (var (index, x) in new[] { (1, -100d), (2, -88d), (5, 88d), (6, 100d) })
                await Assert.That(-115 + 230 * runs[index].From).IsEqualTo(x).Within(WallScan.LineTolerance);
        }
        await Assert.That(scan.RayCount).IsLessThan(1900);
    }

    [Test]
    public async Task A_round_bar_lying_on_the_face_is_proud()
    {
        var bar = Bar(new(50, -100, -8), 10, 200);
        var record = BrepConverter.ToRecordWithRadialUses(Brep.Boolean(Plate(), bar, BrepBooleanOperation.Union));
        var scan = Scan(record, Bottom(record) with { Front = 20, Points = [new(59.9, 0), new(50, 0), default] });
        await Assert.That(scan.Points.SequenceEqual([Proud, Proud, Flat])).IsTrue();
    }

    [Test]
    public async Task A_point_over_a_chamfered_edge_of_the_face_is_off()
    {
        var plate = Plate();
        var edge = EdgeThrough(plate, new(100, 0, 0));
        if (!BrepOperations.TryChamferOpenEdge(BrepConverter.ToRecord(plate), edge, 5, out var record, out _, out _))
            throw new InvalidOperationException("The 5 mm plate chamfer was refused.");
        var scan = Scan(record, Bottom(record) with { Points = [new(97.5, 0), default] });
        await Assert.That(scan.Points.SequenceEqual([Off, Flat])).IsTrue();
    }

    [Test]
    public async Task A_query_the_kernel_refuses_returns_null()
    {
        var record = BrepConverter.ToRecord(Box(default, 10, 10, 10));
        var good = Query(new(0));
        WallQuery[] refused =
        [
            good with { Faces = [new(0), new(99)] },
            good with { Faces = [] },
            good with { Faces = new BrepFaceId[65] },
            good with { Points = [new(double.NaN, 0)] },
            good with { Reach = 2001 },
            good with { Lines = Enumerable.Repeat((default(Point2d), new Point2d(1, 0)), 257).ToArray() },
            good with { Points = new Point2d[4097] },
            good with { Y = good.X },
            good with { Front = -1 },
            good with { Reach = 0 },
        ];
        foreach (var query in refused)
            await Assert.That(BrepOperations.ScanWall(record, query)).IsNull();
    }

    [Test]
    public async Task An_existing_hole_reads_open()
    {
        var record = BrepConverter.ToRecordWithRadialUses(Drill(Plate(), 50));
        var scan = Scan(record, Bottom(record) with { Points = [new(50, 0), default, new(150, 0)] });
        await Assert.That(scan.Points.SequenceEqual([Open, Flat, Off])).IsTrue();
        await Assert.That(scan.Exits[0]).IsEqualTo(0d);
        await Assert.That(scan.Exits[1]).IsEqualTo(20d).Within(1e-6);
        await Assert.That(scan.Exits[2]).IsEqualTo(0d);
        await Assert.That(scan.Tube || scan.Taper).IsFalse();
    }

    [Test]
    public async Task A_stiffener_welded_behind_is_behind()
    {
        var rib = Box(new(-5, -100, 20), 10, 200, 50);
        var record = BrepConverter.ToRecordWithRadialUses(Brep.Boolean(Plate(), rib, BrepBooleanOperation.Union));
        var scan = Scan(record, Bottom(record, 40) with { Points = [default, new(40, 0)] });
        await Assert.That(scan.Points.SequenceEqual([Behind, Flat])).IsTrue();
        await Assert.That(scan.Thickness).IsEqualTo(20d).Within(1e-6);
        await Assert.That(scan.Exits[0]).IsEqualTo(0d);
    }

    [Test]
    public async Task A_holed_faces_open_and_off_cost_few_rays()
    {
        var record = BrepConverter.ToRecordWithRadialUses(Drill(Drill(Plate(), -50), 50));
        var points = new List<Point2d>();
        foreach (var x in new[] { -50, 50 })
        {
            points.Add(new(x, 0));
            for (var i = 0; i < 16; i++)
            {
                var angle = i * Math.PI / 8;
                points.Add(new(x + 9 * Math.Cos(angle), 9 * Math.Sin(angle)));
            }
        }
        points.Add(new(150, 0));
        var scan = Scan(record, Bottom(record) with
        {
            Points = points.ToArray(),
            Lines = new[] { -6, -2, 2, 6 }.Select(y => (new Point2d(-150, y), new Point2d(150, y))).ToArray(),
        });
        await Assert.That(scan.Points.Length).IsEqualTo(35);
        await Assert.That(scan.Points.Take(34).All(value => value == Open)).IsTrue();
        await Assert.That(scan.Points[^1]).IsEqualTo(Off);
        await Assert.That(scan.Lines.Length).IsEqualTo(4);
        foreach (var runs in scan.Lines)
        {
            await Assert.That(runs.Select(run => run.Verdict).SequenceEqual([Off, Flat, Open, Flat, Open, Flat, Off])).IsTrue();
            await Assert.That(runs[0].From).IsEqualTo(0d);
            await Assert.That(-150 + 300 * runs[1].From).IsEqualTo(-100d).Within(WallScan.LineTolerance + 2 * Brep.DefaultTolerance);
            await Assert.That(-150 + 300 * runs[^1].From).IsEqualTo(100d).Within(WallScan.LineTolerance + 2 * Brep.DefaultTolerance);
        }
        await Assert.That(scan.RayCount).IsLessThan(900);
    }

    [Test]
    public async Task A_box_section_face_has_corner_radii_and_a_far_wall()
    {
        var outer = Box(new(-100, -150, 0), 200, 300, 200);
        BrepEdgeId[] edges =
        [
            EdgeThrough(outer, new(100, 0, 0)), EdgeThrough(outer, new(-100, 0, 0)),
            EdgeThrough(outer, new(100, 0, 200)), EdgeThrough(outer, new(-100, 0, 200)),
        ];
        if (!ExactRoundBuilder.TryRoundEdges(outer, edges, 25, out var rounded))
            throw new InvalidOperationException("The four 25 mm corner radii were refused.");
        var record = BrepConverter.ToRecordWithRadialUses(Hollow(rounded));
        var scan = Scan(record, Bottom(record) with { Points = [default, new(90, 0)] });
        await Assert.That(scan.Points.SequenceEqual([Flat, CornerRadius])).IsTrue();
        await Assert.That(scan.Tube).IsTrue();
        await Assert.That(Math.Abs(scan.Exits[0] - 200)).IsLessThan(1e-6);
        await Assert.That(scan.Exits[1]).IsEqualTo(0d);
        await Assert.That(Math.Abs(scan.Thickness - 10)).IsLessThan(1e-6);
    }

    [Test]
    public async Task Each_scan_line_reads_the_same_alone_or_after_others()
    {
        var tube = Hollow(Box(new(-100, -150, 0), 200, 300, 200));
        var pad = Bar(new(40, -150, 190), 15, 300);
        var window = Box(new(85, -151, 50), 20, 151, 100);
        var padded = Brep.Boolean(tube, pad, BrepBooleanOperation.Union);
        var record = BrepConverter.ToRecordWithRadialUses(Brep.Boolean(padded, window, BrepBooleanOperation.Difference));
        var query = Bottom(record);
        var open = (new Point2d(-80, -75), new Point2d(80, -75));
        var closed = (new Point2d(-80, 75), new Point2d(80, 75));
        var alone = Scan(record, query with { Lines = [closed] }).Lines.Single();
        await Assert.That(alone.Select(r => r.Verdict).SequenceEqual([Flat, Behind, Flat])).IsTrue();
        var both = Scan(record, query with { Lines = [open, closed] });
        await Assert.That(both.Lines.Length).IsEqualTo(2);
        await Assert.That(both.Lines[0].Select(r => r.Verdict).SequenceEqual([Flat])).IsTrue();
        await Assert.That(both.Lines[1].SequenceEqual(alone)).IsTrue();
    }

    [Test]
    public async Task Enclosed_box_section_exits_at_the_far_wall_unless_the_section_axis_is_parallel_to_the_ray()
    {
        // Unrounded control for a_box_section_face_has_corner_radii_and_a_far_wall.
        var outer = Box(new(-100, -150, 0), 200, 300, 200);
        var record = BrepConverter.ToRecordWithRadialUses(Hollow(outer));
        var query = Bottom(record) with { Points = [default] };
        var scan = Scan(record, query);
        await Assert.That(scan.Points.Single()).IsEqualTo(Flat);
        await Assert.That(scan.Tube).IsTrue();
        await Assert.That(scan.Thickness).IsEqualTo(10d).Within(1e-6);
        await Assert.That(scan.Exits.Single()).IsEqualTo(200d).Within(1e-6);
        var parallel = Scan(record, query with { SectionAxis = new(0, 0, 1) });
        await Assert.That(parallel.Tube).IsFalse();
        await Assert.That(parallel.Exits.Single()).IsEqualTo(10d).Within(1e-6);
    }

    private static Brep Box(Vector3d position, double x, double y, double z) =>
        BrepPrimitives.CreateBox(Frame3d.Identity.Translate(position), x, y, z);

    private static Brep Plate() => Box(new(-100, -100, 0), 200, 200, 20);

    private static Brep Hollow(Brep outer) =>
        Brep.Boolean(outer, Box(new(-90, -151, 10), 180, 302, 180), BrepBooleanOperation.Difference);

    private static Brep Bar(Point3d origin, double radius, double length) =>
        BrepPrimitives.CreateCylinder(Frame3d.Identity, radius, length)
            .Transform(new(origin, new(1, 0, 0), new(0, 0, -1), new Vector3d(0, 1, 0)));

    private static BrepEdgeId EdgeThrough(Brep body, Point3d point) =>
        Enumerable.Range(0, body.Edges.Length).Select(i => new BrepEdgeId(i))
            .First(edge => body.ClosestPointOnEdge(edge, point) is { Distance: < 1e-6 });

    // Reproduce the final section of i_section and channel directly in the XZ plane.
    // Their box unions and concave edge blends are separate from the wall query.
    private static BrepRecord Section(PlanarProfileSegment[] segments)
    {
        if (!Frame3d.TryCreate(default, new(1, 0, 0), new(0, 0, 1), out var frame))
            throw new InvalidOperationException("Cannot construct the XZ section frame.");
        var body = BrepPrimitives.CreateProfilePrism(new(new([.. segments])), frame, -150, 150);
        return BrepConverter.ToRecordWithRadialUses(body);
    }

    private static BrepRecord ISection(double width = 200, double height = 200, double flange = 12)
    {
        // An 8 mm web and tangent 10 mm root radii meet each flange at x = ±14.
        var half = width / 2;
        var top = height - flange;
        return Section([
            new ProfileLine(new(-half, 0), new(half, 0)),
            new ProfileLine(new(half, 0), new(half, flange)),
            new ProfileLine(new(half, flange), new(14, flange)),
            new ProfileArc(new(14, flange + 10), 10, -Math.PI / 2, -Math.PI / 2),
            new ProfileLine(new(4, flange + 10), new(4, top - 10)),
            new ProfileArc(new(14, top - 10), 10, Math.PI, -Math.PI / 2),
            new ProfileLine(new(14, top), new(half, top)),
            new ProfileLine(new(half, top), new(half, height)),
            new ProfileLine(new(half, height), new(-half, height)),
            new ProfileLine(new(-half, height), new(-half, top)),
            new ProfileLine(new(-half, top), new(-14, top)),
            new ProfileArc(new(-14, top - 10), 10, Math.PI / 2, -Math.PI / 2),
            new ProfileLine(new(-4, top - 10), new(-4, flange + 10)),
            new ProfileArc(new(-14, flange + 10), 10, 0, -Math.PI / 2),
            new ProfileLine(new(-14, flange), new(-half, flange)),
            new ProfileLine(new(-half, flange), new(-half, 0)),
        ]);
    }

    private static Brep Drill(Brep plate, double x) => Brep.Boolean(plate,
        BrepPrimitives.CreateCylinder(Frame3d.Identity.Translate(new(x, 0, -1)), 11, 22), BrepBooleanOperation.Difference);

    private static WallQuery Query(BrepFaceId face) =>
        new([face], default, new(1, 0, 0), new(0, 1, 0), new(0, 1, 0), 500, 5, [], []);

    private static WallQuery Bottom(BrepRecord record, double x = 0) =>
        Query(BrepOperations.FindFaceHits(record, new(x, 0, -1), new(0, 0, 1))[0].Face);

    private static WallScan Scan(BrepRecord record, WallQuery query) =>
        BrepOperations.ScanWall(record, query) ?? throw new InvalidOperationException("The kernel refused a valid wall scan.");
}
