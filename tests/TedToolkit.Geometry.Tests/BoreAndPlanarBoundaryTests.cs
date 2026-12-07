// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.Collections.Immutable;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class BoreAndPlanarBoundaryTests
{
    private static readonly Vector3d Z = new(0, 0, 1);
    private const double Margin = 1d / 64;
    private const double HalfWidth = 1d / 256;
    private static readonly PolygonFootprint2d Square = new([default, new(10, 0), new(10, 10), new(0, 10)]);
    private static readonly PolygonFootprint2d Frame = Square with { Holes = [[new(2, 2), new(8, 2), new(8, 8), new(2, 8)]] };
    private static readonly PolygonFootprint2d Thin = new([new(-HalfWidth, -1), new(HalfWidth, -1), new(HalfWidth, 1), new(-HalfWidth, 1)]);
    private static readonly ImmutableArray<Point2d> Board = [new(-20, 0), new(20, 0), new(20, 40), new(-20, 40)];

    [Test]
    [Arguments("rel-same")]
    [Arguments("rel-shares")]
    [Arguments("rel-touch")]
    [Arguments("rel-touch-slack")]
    [Arguments("rel-apart")]
    [Arguments("rel-blind-apart")]
    [Arguments("rel-blind-shares")]
    [Arguments("rel-blind-same")]
    [Arguments("rel-blind-touch")]
    [Arguments("rel-blind-short")]
    [Arguments("rel-mixed-same-axis")]
    [Arguments("rel-mixed-side")]
    [Arguments("rel-near-coaxial")]
    [Arguments("rel-past-coaxial")]
    [Arguments("rel-slanted")]
    [Arguments("rel-opposed")]
    public async Task Should_classify_bore_relations_with_radial_and_axial_clearance(string key)
    {
        var through = At(0);
        var top = At(0, 3, 8);
        (BoreDefinition a, BoreDefinition b) = key switch
        {
            "rel-same" => (through, At(0)),
            "rel-shares" => (through, At(5)),
            "rel-touch" => (through, At(6)),
            "rel-touch-slack" => (through, At(6.0000001)),
            "rel-apart" => (through, At(6.00002)),
            "rel-blind-apart" => (top, At(3, -8, -3)),
            "rel-blind-shares" => (top, At(3, 5, 10)),
            "rel-blind-same" => (top, At(0, 10, 5)),
            "rel-blind-touch" => (top, At(0, -5, 3)),
            "rel-blind-short" => (top, At(0, -5, 3.000001)),
            "rel-mixed-same-axis" => (top, through),
            "rel-mixed-side" => (top, At(4)),
            "rel-near-coaxial" => (through, At(.000399)),
            "rel-past-coaxial" => (through, At(.000401)),
            "rel-slanted" => (through, At(1) with { Axis = new(.6, 0, -.8) }),
            "rel-opposed" => (top, At(0, 7, 4) with { Axis = new(0, 0, -1) }),
            _ => throw new InvalidOperationException("Unknown bore relation fixture."),
        };
        await Compare(key, [(double)BoreOperations.GetRelation(a, b)]);
    }

    [Test]
    public async Task Should_preserve_axis_signs_and_handle_degenerate_directions()
    {
        await Compare("sense-same", [(double)BoreOperations.GetAxisSense(Z, new(0, 0, 3))]);
        await Compare("sense-opposed", [(double)BoreOperations.GetAxisSense(new(0, 0, 2), new(0, 0, -1))]);
        await Compare("sense-skew", [(double)BoreOperations.GetAxisSense(Z, new(0, 1, 0))]);
        await Compare("sense-zero", [(double)BoreOperations.GetAxisSense(default, Z)]);
        await Compare("sense-tiny", [(double)BoreOperations.GetAxisSense(new(0, 0, 1e-13), Z)]);
        await Compare("sense-within", [(double)BoreOperations.GetAxisSense(Z, Tipped(.02559))]);
        await Compare("sense-beyond", [(double)BoreOperations.GetAxisSense(Z, Tipped(.02561))]);
        await Compare("sense-anti-within", [(double)BoreOperations.GetAxisSense(Z, Tipped(179.97441))]);
        await Compare("sense-anti-beyond", [(double)BoreOperations.GetAxisSense(Z, Tipped(179.97439))]);
        var origin = new Point3d(1, 0, 0);
        var point = new Point3d(4, 4, 9);
        await Compare("axis-levels", [BoreOperations.GetAxialLevel(origin, new(0, 0, 2), point),
            BoreOperations.GetAxialLevel(origin, new(0, 0, -2), point),
            BoreOperations.GetRadialDistance(origin, new(0, 0, 2), point),
            BoreOperations.GetRadialDistance(origin, default, point)]);
    }

    [Test]
    public async Task Should_measure_face_endpoints_and_merge_neighbor_runs_in_portable_records()
    {
        var cylinder = BrepPrimitives.CreateCylinder(Frame3d.Identity, 3, 10);
        var encoded = BrepConverter.ToRecordWithRadialUses(cylinder);
        var record = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(encoded))!;
        var wall = record.Faces.Select((face, index) => (face, index)).Single(pair => pair.face.SurfaceLabel is CylinderSurfaceRecord).index;
        var caps = Enumerable.Range(0, record.Faces.Length).Where(i => i != wall).ToArray();
        var single = record.Faces[wall].Loops[0];
        var unlisted = BrepConverter.ToRecord(cylinder);

        await Compare("extent-wall", Extent(record, [wall], new(1, 0, 1), Z));
        await Compare("extent-all-reversed", Extent(record, [wall, .. caps], new(0, 0, 1), new(0, 0, -1)));
        await Compare("extent-none", Extent(record, [], default, Z));
        await Compare("extent-missing", Extent(record, [wall, int.MaxValue], default, Z));
        await Compare("loops-wall", Boundaries(record, wall, []));
        await Compare("loops-wall-group", Boundaries(record, wall, [caps[0]]));
        await Compare("loops-wall-all", Boundaries(unlisted, wall, caps));
        await Compare("loops-cap", Boundaries(record, caps[0], [wall]));
        await Compare("loops-missing", Boundaries(record, int.MaxValue, []));
        await Assert.That(Boundaries(record, wall, caps).SequenceEqual(Boundaries(unlisted, wall, caps))).IsTrue();

        var point = record with
        {
            Faces = record.Faces.SetItem(wall, record.Faces[wall] with { Loops = [single] }),
            Loops = record.Loops.SetItem(single, LoopRecord.FromVertex(0)),
        };
        await Compare("extent-point", Extent(point, [wall], default, Z));
        await Compare("loops-point", Boundaries(point, wall, []));

        var loop = record.Loops[single];
        var trim = loop.Trims[0];
        var badEdge = record with { Loops = record.Loops.SetItem(single, loop with { Trims = loop.Trims.SetItem(0, trim with { Edge = int.MaxValue }) }) };
        await Compare("loops-invalid-edge", Boundaries(badEdge, wall, []));
        await Compare("extent-invalid-edge", Extent(badEdge, [wall], default, Z));
        var edge = trim.Edge!.Value;
        var badVertex = record with { Edges = record.Edges.SetItem(edge, record.Edges[edge] with { StartVertex = int.MaxValue }) };
        await Compare("extent-invalid-vertex", Extent(badVertex, [wall], default, Z));

        int[][] neighbors = [[1], [1], [2], [2], [3], [1], [0], [2, 3, 1]];
        var split = record with
        {
            Faces = [record.Faces[wall] with { Loops = [0, 1] }, .. Enumerable.Repeat(record.Faces[wall] with { Loops = [] }, 3)],
            Loops = [Loop(0, 1, 2, 3, 4, 5), Loop(6, 4, 6, 7, 0)],
            Edges = [.. neighbors.Select(ids => record.Edges[0] with
            {
                Uses = [new(0, 0, 0, false), .. ids.Select(id => new EdgeUseReferenceRecord(id, 0, 0, false))],
            })],
        };
        await Compare("loops-split-neighbors", Boundaries(split, 0, [1]));
        await Compare("loops-split-multi", Boundaries(split, 0, [1, 3]));

        LoopRecord Loop(params int[] indices) => new([.. indices.Select(index => trim with { Edge = index })]);
    }

    [Test]
    public async Task Should_sort_and_merge_line_cuts_and_exclude_endpoints()
    {
        Point2d[] points = [default, new(10, 0), new(4, 0), new(4, 0), new(7, .5), new(12, 0)];
        await Compare("split-line", Split(default, new(10, 0), points, 1e-6));
        await Compare("split-zero", Split(default, default, points, 1e-6));
        await Compare("split-invalid", Split(default, new(double.PositiveInfinity, 0), points, 1e-6));
        await Compare("split-tolerance", Split(default, new(10, 0), points, double.NaN));
        Point2d[] stations = [new(1, 0), new(9, 0), new(8, 0), new(4, 1), new(4.5, 0), new(5.2, 0),
            new(2, 1.1), new(double.NaN, 0), new(4, .5)];
        await Compare("split-stations", Split(default, new(10, 0), stations, 1));
        await Compare("split-reversed", Split(new(10, 0), default, stations, 1));
    }

    [Test]
    [Arguments("path-enter")]
    [Arguments("path-single")]
    [Arguments("path-boundary")]
    [Arguments("path-single-boundary")]
    [Arguments("path-corner")]
    [Arguments("path-sliver")]
    [Arguments("path-hole")]
    [Arguments("path-frame")]
    [Arguments("path-thin")]
    [Arguments("path-thin-split")]
    [Arguments("path-thin-seam")]
    [Arguments("path-thin-start")]
    [Arguments("path-thin-end")]
    [Arguments("path-empty")]
    [Arguments("path-across-two")]
    public async Task Should_detect_interior_crossings_even_when_thinner_than_the_margin(string key)
    {
        const double near = 1e-6;
        (Point2d[] Path, PolygonFootprint2d[] Regions) input = key switch
        {
            "path-enter" => ([new(-5, 5), new(15, 5)], [Square]),
            "path-single" => ([new(5, 5)], [Square]),
            "path-boundary" => ([new(0, -5), new(0, 15)], [Square]),
            "path-single-boundary" => ([new(0, 5)], [Square]),
            "path-corner" => ([new(-1, 1), new(1, -1)], [Square]),
            "path-sliver" => ([new(near, near), new(10 - near, near), new(10 - near, 10 - near),
                new(near, 10 - near), new(near, near)], [Square]),
            "path-hole" => ([new(5, 5)], [Frame]),
            "path-frame" => ([new(1, 5)], [Frame]),
            "path-thin" => ([new(-1, 0), new(1, 0)], [Thin]),
            "path-thin-split" => ([new(-1, 0), default, new(1, 0)], [Thin]),
            "path-thin-seam" => ([default, new(1, 0), new(1, 5), new(-1, 5), new(-1, 0), default], [Thin]),
            "path-thin-start" => ([default, new(1, 0)], [Thin]),
            "path-thin-end" => ([new(-1, 0), default], [Thin]),
            "path-empty" => ([], [Frame]),
            "path-across-two" => ([new(-1, 0), new(1, 0)], [Square, Thin]),
            _ => throw new InvalidOperationException("Unknown footprint fixture."),
        };
        await Compare(key, [Flag(PlanarProfileOperations.PathRunsInside(input.Path, input.Regions, Margin))]);
    }

    [Test]
    [Arguments("drill-along", 0d, 1d, 4d, .5, 0d)]
    [Arguments("drill-across", 0d, 1d, 4d, .5, Math.PI / 2)]
    [Arguments("drill-short-width", 0d, 1d, .5, 4d, 0d)]
    [Arguments("drill-round-touch", 0d, .5, 1d, 1d, 0d)]
    [Arguments("drill-round-clear", 0d, .51, 1d, 1d, 0d)]
    [Arguments("drill-corner-touch", 20.3, -.3, 1d, 1d, 0d)]
    [Arguments("drill-corner-clear", 20.4, -.4, 1d, 1d, 0d)]
    [Arguments("drill-middle-crosses", 0d, 0d, 4d, .1, Math.PI / 2)]
    [Arguments("drill-center-clear", 0d, 20d, 3.2, 3.2, 0d)]
    [Arguments("drill-position-invalid", double.NaN, 1d, 1d, 1d, 0d)]
    [Arguments("drill-size-negative", 0d, .5, -1d, 1d, 0d)]
    [Arguments("drill-angle-invalid", 0d, .5, 1d, 1d, double.NaN)]
    [Arguments("drill-zero", 0d, 0d, 0d, 0d, 0d)]
    [Arguments("drill-zero-width", 0d, .5, 0d, 1d, 0d)]
    public async Task Should_match_contact_of_round_and_slotted_openings_with_outlines(string key, double x, double y,
        double width, double height, double angle) =>
        await Compare(key, [Flag(PlanarProfileOperations.DrillReachesOutlines(new(new(x, y), width, height, angle), [Board]))]);

    [Test]
    public async Task Should_measure_drill_wall_slack_chord_sag_and_slot_direction()
    {
        var slot = new DrilledOpening2d(default, 4, 1, Math.PI / 2);
        await Compare("wall-straight", [Flag(slot.IsOnWall(new(.5, 1)))]);
        await Compare("wall-end", [Flag(slot.IsOnWall(new(0, -2)))]);
        await Compare("wall-chord", [Flag(slot.IsOnWall(new(0, 1.998)))]);
        await Compare("wall-outside", [Flag(slot.IsOnWall(new(2, 0)))]);
        await Compare("wall-invalid", [Flag(slot.IsOnWall(new(.5, double.PositiveInfinity)))]);

        var round = new DrilledOpening2d(default, 1, 1, 0);
        var p = AtAngle(15);
        var q = AtAngle(45);
        Point2d[] points = [p, new((p.X + q.X) / 2, (p.Y + q.Y) / 2), q];
        await Compare("wall-side-sag", [Flag(PlanarProfileOperations.IsSideOnDrillWall(round, points, .02))]);
        await Compare("wall-side-no-sag", [Flag(PlanarProfileOperations.IsSideOnDrillWall(round, points, 0))]);
        await Compare("wall-side-no-points", [Flag(PlanarProfileOperations.IsSideOnDrillWall(round, [], .02))]);
        await Compare("wall-side-invalid", [Flag(PlanarProfileOperations.IsSideOnDrillWall(round, points, double.NaN))]);
        Point2d[] targets = [new(2, 1), new(1, 4), new(0, 1), new(1, 1), new(double.NaN, 1)];
        await Compare("drill-directions", targets.Select(point => PlanarProfileOperations.GetDrillDirectionAngle(new(1, 1), point)).ToArray());
        static Point2d AtAngle(double degrees)
        {
            var (s, c) = Math.SinCos(double.DegreesToRadians(degrees));
            return new(c / 2, s / 2);
        }
    }

    private static BoreDefinition At(double x) => new(new(x, 0, 0), Z, 3);
    private static BoreDefinition At(double x, double floor, double start) =>
        At(x) with { BlindSpan = new LineSegment3d(new(x, 0, floor), new(x, 0, start)) };

    private static Vector3d Tipped(double angle)
    {
        var (s, c) = Math.SinCos(double.DegreesToRadians(angle));
        return new(s, 0, c);
    }

    private static double[] Extent(BrepRecord record, int[] faces, Point3d origin, Vector3d axis) =>
        BoreOperations.TryGetFaceExtent(record, faces, origin, axis, out var extent)
            ? [1, extent.AxialSpan.Min, extent.AxialSpan.Max, extent.RadialReach]
            : [0];

    private static double[] Boundaries(BrepRecord record, int face, int[] group) =>
        BoreOperations.TryGetFaceBoundaryRuns(record, face, group, out var boundaries)
            ? [1, .. boundaries.SelectMany(row => new double[] { row.GroupRuns, row.OutsideRuns, Flag(row.ClosesAtSeam) })]
            : [0];

    private static double[] Split(Point2d start, Point2d end, Point2d[] points, double tolerance)
    {
        var cuts = PlanarProfileOperations.GetSplitParameters(start, end, points, tolerance);
        return [cuts.Length, .. cuts];
    }

    private static double Flag(bool result) => result ? 1 : 0;

    private static async Task Compare(string key, double[] actual)
    {
        var native = await SolidCoreReference.ReadObservations("bore_and_planar_boundaries", "TEDTOOLKIT_BORE_AND_PLANAR_BOUNDARIES_REFERENCE");
        var expected = native[key];
        await Assert.That(actual.Length).IsEqualTo(expected.Length).Because(key);
        for (var i = 0; i < actual.Length; i++)
            await Assert.That(actual[i]).IsEqualTo(expected[i]).Within(1e-9).Because($"{key}, value {i}");
    }
}
