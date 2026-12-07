using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class MidSheetGeometryTests
{
    private const double Width = .087;
    private const double Tolerance = 1e-6;
    private static readonly Coordinate3[] Rim = [new(40, 0, 0), new(40, 30, 0), new(40, 30, 2), new(40, 0, 2)];
    private static readonly PlanarProfileRegionRecord Narrow = Rectangle(50, 9.99, 150, 10);
    private static readonly PlanarProfileRegionRecord Square = Rectangle(0, 0, 1, 1);

    [Test]
    public async Task Should_match_native_flat_wall_rims_and_scaled_normals()
    {
        var native = await ReadNative();
        MidSheetWallRecord flat = Flat(5);
        var restored = JsonSerializer.Deserialize<MidSheetWallRecord>(JsonSerializer.Serialize(flat))!;
        await SplineSpaceTests.Match([
            Holds(restored, Rim, 0),
            Holds(flat, [new(40, 25, 2), new(40, 25, 16)], 1e-6),
            Holds(flat, [new(0, 0, 2 + 1e-7)], 1e-6),
            Holds(flat, [new(0, 0, -2e-6)], 1e-6),
            Holds(flat, [], 0),
            Holds(Flat(1e200), Rim, 0),
            Holds(Flat(1e-215), Rim, 0),
        ], native["flat-wall"], "flat wall containment");
        await Assert.That(restored).IsEqualTo(flat);
    }

    [Test]
    public async Task Should_match_native_drafted_and_cylindrical_walls()
    {
        var native = await ReadNative();
        var (sin, cos) = Math.SinCos(Math.PI / 60);
        var draft = new List<double>();
        foreach (var scale in new[] { 1d, 1e200, 1e-215 })
        {
            var wall = new MidSheetWallRecord.Drafted(new(new(0, 0, 2), new(-sin * scale, 0, cos * scale)),
                new(default, new(0, 0, -scale)));
            draft.AddRange([Holds(wall, [new(5, 0, 1)], 0), Holds(wall, [new(5, 0, 5)], 0),
                Holds(wall, [new(5, 0, -1e-6)], 1e-5)]);
        }
        await SplineSpaceTests.Match(draft.ToArray(), native["drafted-wall"], "drafted wall containment");
        var shell = Shell(8, 10, new(0, 0, -3));
        var s = 9 * Math.Sqrt(.5);
        await SplineSpaceTests.Match([
            Holds(shell, [new(9, 2, 50), new(11, 2, 50), new(1 + s, 2 + s, 50)], 0),
            Holds(shell, [new(1, 2, 50)], 1e-6),
            Holds(shell, [new(12, 2, 0)], 1e-6),
            Holds(shell, [new(8.999999, 2, -10)], 1.0001e-6),
        ], native["round-wall"], "round wall containment");
    }

    [Test]
    public async Task Should_match_native_refusals_for_invalid_walls_inputs_and_point_limits()
    {
        var native = await ReadNative();
        var flat = Flat(5);
        await SplineSpaceTests.Match([
            Holds(flat, Rim, double.NaN),
            Holds(flat, Rim, -1),
            Holds(flat, [new(double.PositiveInfinity, 0, 0)], 0),
            Holds(Flat(0), Rim, 0),
            Holds(Shell(5, 5, new(0, 0, 1)), Rim, 0),
            Holds(Shell(0, 5, new(0, 0, 1)), Rim, 0),
            Holds(Shell(1, 5, default), Rim, 0),
            Holds(flat, new Coordinate3[MidSheetGeometry3d.MaximumPoints + 1], 0),
        ], native["wall-refusals"], "wall refusals");
    }

    [Test]
    public async Task Should_match_native_vector_area_for_tilted_reversed_and_distant_polygons()
    {
        var native = await ReadNative();
        Coordinate3[] rect = [new(2, 1, 0), new(40, 1, 0), new(40, 1, 20), new(2, 1, 20)];
        Coordinate3[] l = [new(0, 0, 5), new(40, 0, 5), new(40, 2, 5), new(2, 2, 5), new(2, 30, 5), new(0, 30, 5)];
        const double far = 1 << 27;
        Coordinate3[] translated = [new(far, far, 0), new(far + 1, far, 0), new(far + 1, far + 1, 0), new(far, far + 1, 0)];
        await SplineSpaceTests.Match([
            PolygonArea(rect), PolygonArea(l), PolygonArea(l.Reverse().ToArray()),
            PolygonArea([default, new(2, 0, 0), new(0, 2, 2)]), PolygonArea(rect.AsSpan(0, 2)), PolygonArea([]),
            PolygonArea(translated),
            Flag(!MidSheetOperations.TryGetPolygonArea([new(double.NaN, 0, 0)], out _)),
            Flag(!MidSheetOperations.TryGetPolygonArea(new Coordinate3[MidSheetGeometry3d.MaximumPoints + 1], out _)),
        ], native["polygon-area"], "polygon vector area");
        await Assert.That(PolygonArea(translated)).IsEqualTo(1);
    }

    [Test]
    public async Task Should_match_native_plane_projection_and_read_back_the_frame_coordinates()
    {
        var native = await ReadNative();
        var plane = new OutwardPlaneRecord(new(0, 0, 1), new(0, 0, -2));
        var f = new FrameRecord(new(0, 0, 1), new(0, 1, 0), new(-1, 0, 0));
        var point = new Coordinate3(5, 7, 9);
        await Assert.That(MidSheetOperations.TryProjectToPlane(plane, point, out var dropped)).IsTrue();
        await Assert.That(MidSheetOperations.TryReadInFrame(f, point, out var uv)).IsTrue();
        await Assert.That(MidSheetOperations.TryReadFromFrame(f, uv, out var built)).IsTrue();
        await SplineSpaceTests.Match([
            .. Values(dropped), uv.X, uv.Y, .. Values(built),
            Flag(!MidSheetOperations.TryProjectToPlane(plane with { Normal = default }, default, out _)),
            Flag(!MidSheetOperations.TryReadInFrame(f, new(double.NaN, 0, 0), out _)),
            Flag(!MidSheetOperations.TryReadFromFrame(f, new(0, double.PositiveInfinity), out _)),
        ], native["projection-and-frame"], "mid-sheet plane operations");
        await Assert.That(dropped).IsEqualTo(built);
    }

    [Test]
    [Arguments("strip")]
    [Arguments("wide-enough")]
    [Arguments("square")]
    [Arguments("separate-regions")]
    [Arguments("joined-strip")]
    [Arguments("thin-ring")]
    [Arguments("empty")]
    public async Task Should_match_native_nine_region_intersection(string key)
    {
        var native = await ReadNative();
        var side = 1.04 * Width;
        PlanarProfileRegionRecord[] regions = key switch
        {
            "strip" => [Narrow],
            "wide-enough" => [Rectangle(0, 0, side, side)],
            "square" => [Square],
            "separate-regions" => [Square, Narrow],
            "joined-strip" => [.. PlanarProfileOperations.Boolean([Square], [Rectangle(1, .5, 100, .51)], PlanarBooleanOperation.Union, Tolerance)],
            "thin-ring" => [new(Octagon(.51, false), [Octagon(.49, true)])],
            _ => [],
        };
        var width = key switch { "empty" => double.NaN, "thin-ring" => 1, _ => Width };
        var result = MidSheetOperations.Erode(regions, width, Tolerance);
        var expected = native[key];
        await Assert.That(result.Length).IsEqualTo((int)expected[0]);
        if (result.IsEmpty)
            return;
        var material = result.Select(PlanarProfileConverter.ToKernel).ToArray();
        var points = material.SelectMany(region => region.Outer.Segments.Select(edge => edge.Start)).ToArray();
        double[] measured = [points.Min(point => point.X), points.Min(point => point.Y),
            points.Max(point => point.X), points.Max(point => point.Y), GussetGeometry3d.GetMaterialArea(material)];
        for (var i = 0; i < measured.Length; i++)
            await Assert.That(Math.Abs(measured[i] - expected[i + 1])).IsLessThan(2e-6);
        await Assert.That(material.All(region => region.Outer.IsClosed(Tolerance))).IsTrue();
    }

    [Test]
    public async Task Should_match_native_copy_order_and_refuse_invalid_erosion_widths()
    {
        var native = await ReadNative();
        var source = PlanarProfileConverter.ToKernel(Square);
        var copies = MidSheetGeometry3d.CreateErodingCopies([source], .2);
        await SplineSpaceTests.Match([copies.Length, .. copies.SelectMany(copy =>
        {
            var point = copy[0].Outer.Segments[0].Start;
            return new[] { point.X, point.Y };
        })], native["eroding-copies"], "ordered translated regions");
        var actual = new List<double>();
        foreach (var width in new[] { 0, -1, double.NaN, double.PositiveInfinity })
        {
            var rejected = false;
            try { _ = MidSheetOperations.Erode([Narrow], width, Tolerance); }
            catch (ArgumentOutOfRangeException) { rejected = true; }
            actual.Add(Flag(rejected));
        }
        await SplineSpaceTests.Match(actual.ToArray(), native["erosion-refusals"], "erosion width validation");
    }

    [Test]
    public async Task Should_translate_profile_controls_and_holes_without_changing_the_curve_parameters()
    {
        var circle = new ProfileArc(default, 10, .2, Math.Tau);
        var conic = new ProfileConic(new(0, 0), new(1, 2), new(2, 0), .55);
        var bezier = new ProfileBezier([new(2, 0), new(1, -1), new(0, 0)]);
        var region = new PlanarProfileRegion(new([circle]), [new([conic, bezier])]);
        var copies = MidSheetGeometry3d.CreateErodingCopies([region], 2);
        var shifted = copies[1][0];
        var directed = new Vector2d(1, 0);
        await Check(circle, shifted.Outer.Segments[0], directed);
        await Check(conic, shifted.Holes[0].Segments[0], directed);
        await Check(bezier, shifted.Holes[0].Segments[1], directed);

        static async Task Check(PlanarProfileSegment before, PlanarProfileSegment after, Vector2d delta)
        {
            var parameter = .37;
            var offset = after.Evaluate(parameter).OffsetFrom(before.Evaluate(parameter));
            await Assert.That(offset.X).IsEqualTo(delta.X).Within(1e-12);
            await Assert.That(offset.Y).IsEqualTo(delta.Y).Within(1e-12);
        }
    }

    private static MidSheetWallRecord.Flat Flat(double scale) => new(new(new(7, -3, 2), new(0, 0, scale)), 2);
    private static MidSheetWallRecord.Round Shell(double inner, double outer, Coordinate3 axis) => new(new(1, 2, 0), axis, inner, outer);
    private static double Holds(MidSheetWallRecord wall, ReadOnlySpan<Coordinate3> points, double slack) =>
        MidSheetOperations.TryWallHolds(wall, points, slack, out var result) ? Flag(result) : -1;
    private static double PolygonArea(ReadOnlySpan<Coordinate3> corners) =>
        MidSheetOperations.TryGetPolygonArea(corners, out var area) ? area : throw new InvalidOperationException("Invalid polygon fixture.");
    private static double[] Values(Coordinate3 p) => [p.X, p.Y, p.Z];
    private static double Flag(bool value) => value ? 1 : 0;

    private static PlanarProfileRegionRecord Rectangle(double x0, double y0, double x1, double y1) =>
        new(Polygon([new(x0, y0), new(x1, y0), new(x1, y1), new(x0, y1)]), []);

    private static PlanarProfileLoopRecord Octagon(double radius, bool reverse)
    {
        var c = Math.Sqrt(.5);
        Coordinate2[] points = [new(1, 0), new(c, c), new(0, 1), new(-c, c), new(-1, 0), new(-c, -c), new(0, -1), new(c, -c)];
        if (reverse)
            Array.Reverse(points);
        return Polygon(points.Select(point => new Coordinate2(point.X * radius, point.Y * radius)).ToArray());
    }

    private static PlanarProfileLoopRecord Polygon(Coordinate2[] points) =>
        new([.. points.Select((point, i) => new ProfileLineRecord(point, points[(i + 1) % points.Length]))]);

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("mid_sheet", "TEDTOOLKIT_MID_SHEET_REFERENCE");
}
