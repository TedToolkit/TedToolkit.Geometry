// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays solidcore-ops/src/wall_scan_tests.rs against the public record operation.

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
    public async Task Enclosed_box_section_exits_at_the_far_wall_unless_the_section_axis_is_parallel_to_the_ray()
    {
        // Unrounded control for a_box_section_face_has_corner_radii_and_a_far_wall.
        var outer = Box(new(-100, -150, 0), 200, 300, 200);
        var inner = Box(new(-90, -151, 10), 180, 302, 180);
        var record = BrepConverter.ToRecordWithRadialUses(Brep.Boolean(outer, inner, BrepBooleanOperation.Difference));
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

    private static Brep Drill(Brep plate, double x) => Brep.Boolean(plate,
        BrepPrimitives.CreateCylinder(Frame3d.Identity.Translate(new(x, 0, -1)), 11, 22), BrepBooleanOperation.Difference);

    private static WallQuery Query(BrepFaceId face) =>
        new([face], default, new(1, 0, 0), new(0, 1, 0), new(0, 1, 0), 500, 5, [], []);

    private static WallQuery Bottom(BrepRecord record, double x = 0) =>
        Query(BrepOperations.FindFaceHits(record, new(x, 0, -1), new(0, 0, 1))[0].Face);

    private static WallScan Scan(BrepRecord record, WallQuery query) =>
        BrepOperations.ScanWall(record, query) ?? throw new InvalidOperationException("The kernel refused a valid wall scan.");
}
