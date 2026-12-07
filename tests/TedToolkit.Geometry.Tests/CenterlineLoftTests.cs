using System.Collections.Immutable;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class CenterlineLoftTests
{
    private const double Radius = 10;
    private static readonly Vector3d X = new(1, 0, 0);
    private static readonly Vector3d Y = new(0, 1, 0);
    private static readonly Vector3d Z = new(0, 0, 1);

    [Test]
    [Arguments("line-interior")]
    [Arguments("line-start")]
    [Arguments("line-end")]
    [Arguments("line-clear")]
    [Arguments("shared-end")]
    [Arguments("arc-one")]
    [Arguments("arc-two")]
    [Arguments("arc-tangent")]
    [Arguments("arc-opposite-tangent")]
    [Arguments("arc-multiple-turns")]
    [Arguments("arc-parallel-clear")]
    public async Task Should_match_native_ordered_analytic_plane_crossings(string key)
    {
        var native = await ReadNative();
        var line = VerticalPath();
        var half = ArcPath(Math.PI);
        (SweepStationPath Path, Plane3d Plane) fixture = key switch
        {
            "line-interior" => (line, ZPlane(4)),
            "line-start" => (line, ZPlane(0)),
            "line-end" => (line, ZPlane(10)),
            "line-clear" => (line, ZPlane(12)),
            "shared-end" => (new([VerticalPiece(0, 5), VerticalPiece(5, 10)]), ZPlane(5)),
            "arc-one" => (half, new(new(5, 0, 0), X)),
            "arc-two" => (half, new(new(0, 5, 0), Y)),
            "arc-tangent" => (half, new(new(0, 10, 0), Y)),
            "arc-opposite-tangent" => (ArcPath(1.5 * Math.PI), new(new(-10, 0, 0), X)),
            "arc-multiple-turns" => (ArcPath(2.5 * Math.PI), new(new(0, 5, 0), Y)),
            "arc-parallel-clear" => (half, ZPlane(2)),
            _ => throw new ArgumentOutOfRangeException(nameof(key)),
        };
        var crossings = fixture.Path.GetPlaneCrossings(fixture.Plane);
        await SplineSpaceTests.Match(crossings.ToArray(), native[key], key);
    }

    [Test]
    public async Task Should_match_plane_crossing_refusals_for_infinite_or_unsupported_intersections()
    {
        var native = await ReadNative();
        var half = ArcPath(Math.PI);
        await SplineSpaceTests.Match([
            Refused(() => VerticalPath().GetPlaneCrossings(new(default, X))),
            Refused(() => half.GetPlaneCrossings(ZPlane(0))),
            Refused(() => half.GetPlaneCrossings(default)),
            Refused(() => ArcPath(1, 1).GetPlaneCrossings(ZPlane(0))),
        ], native["plane-refusals"], "invalid path and plane intersections");
    }

    [Test]
    public async Task Should_match_the_nearest_section_crossing_and_require_a_unique_order()
    {
        var native = await ReadNative();
        var half = ArcPath(Math.PI);
        var line = VerticalPath();
        var corner = new SweepStationPath([VerticalPiece(0, 5), new(new LineSegment3d(new(0, 0, 5), new(5, 0, 5)))]);
        await SplineSpaceTests.Match(CenterlineLoftGeometry.GetSectionFractions(half, [About(8), About(-7)]).ToArray(),
            native["nearest-crossings"], "nearest of two crossings");
        await SplineSpaceTests.Match(CenterlineLoftGeometry.GetSectionFractions(line, [ZPlane(10), ZPlane(4), ZPlane(0)]).ToArray(),
            native["descending-crossings"], "descending crossings");
        await SplineSpaceTests.Match([
            Refused(() => CenterlineLoftGeometry.GetSectionFractions(half, [About(8), About(0)])),
            Refused(() => CenterlineLoftGeometry.GetSectionFractions(corner, [ZPlane(0), ZPlane(4)])),
            Refused(() => CenterlineLoftGeometry.GetSectionFractions(line, [ZPlane(0), ZPlane(12)])),
            Refused(() => CenterlineLoftGeometry.GetSectionFractions(line, [ZPlane(0), ZPlane(8), ZPlane(4)])),
            Refused(() => CenterlineLoftGeometry.GetSectionFractions(line, [ZPlane(4), ZPlane(4)])),
        ], native["section-refusals"], "invalid or ambiguous section sequence");
    }

    [Test]
    public async Task Should_match_the_straightened_plane_axes_offsets_and_middles()
    {
        var native = await ReadNative();
        CenterlineSectionPlaneRecord[] sections =
        [
            new(new(new(10, 0, 0), new(1, 0, 0), new(0, 0, 1)), new(10, 0, 0)),
            new(new(new(0, 11, 0), new(0, 1, 0), new(0, 0, 1)), new(0, 10, 0)),
        ];
        var path = ArcPath(Math.PI / 2);
        var moved = BrepOperations.StraightenCenterlineSections(path, sections);
        await SplineSpaceTests.Match([.. moved.SelectMany(plane =>
            Values(plane.Frame.Origin).Concat(Values(plane.Frame.XAxis)).Concat(Values(plane.Frame.YAxis)).Concat(Values(plane.Middle)))],
            native["straightened"], "straightened placement and reference middle");
        await SplineSpaceTests.Match([.. moved.SelectMany(plane =>
            Values(plane.Frame.Origin).Concat(Values(plane.Frame.XAxis)).Concat(Values(plane.Frame.YAxis)))],
            native["straightened-ops"], "portable straightened planes");
        var original = sections[0];
        var invalid = original with { Frame = original.Frame with { XAxis = new(0, 0, 1) } };
        await SplineSpaceTests.Match([Refused(() => BrepOperations.StraightenCenterlineSections(path, [invalid]))],
            native["straightening-refusals"], "invalid plane axes");
    }

    [Test]
    public async Task Should_match_fractions_and_transport_on_a_line_tangent_to_an_arc()
    {
        var native = await ReadNative();
        var lead = new Point3d(10, -5, 0);
        var start = new Point3d(10, 0, 0);
        var end = new Point3d(0, 10, 0);
        var path = new SweepStationPath([new(new LineSegment3d(lead, start)),
            new(new SweepPathRotation(start, default, Z, Math.PI / 2))]);
        var fractions = CenterlineLoftGeometry.GetSectionFractions(path, [new(lead, Y), new(start, Y), new(end, X)]);
        var straightened = CenterlineLoftGeometry.Straighten(path, [new(lead, X, Z, lead), new(new(0, 11, 0), Y, Z, end)]);
        double[] values = [.. fractions, .. straightened.SelectMany(p =>
            Values(Write(p.Origin)).Concat(Values(new(p.XAxis.X, p.XAxis.Y, p.XAxis.Z)))
                .Concat(Values(new(p.YAxis.X, p.YAxis.Y, p.YAxis.Z))).Concat(Values(Write(p.Middle))))];
        await SplineSpaceTests.Match(values, native["mixed-path"], "line-to-arc transport");
    }

    [Test]
    [Arguments("bend-loft")]
    [Arguments("reverse-loft")]
    [Arguments("open-loft")]
    [Arguments("straight-loft")]
    [Arguments("three-section-loft")]
    public async Task Should_match_geometry_topology_and_wire_count_after_record_round_trip(string key)
    {
        var native = await ReadNative();
        var first = BendSection(1, 0);
        var last = BendSection(2, Math.PI / 2);
        var path = ArcPath(Math.PI / 2);
        var cap = key != "open-loft";
        RailLoftSection[] sections = key switch
        {
            "bend-loft" => [first, last],
            "reverse-loft" => [last, first],
            "open-loft" => [first with { Curves = [first.Curves[0]] }, last with { Curves = [last.Curves[0]] }],
            "straight-loft" => [FlatSection(1, 0), FlatSection(2, 10)],
            "three-section-loft" => [FlatSection(1, 0), FlatSection(3, 5), FlatSection(2, 10)],
            _ => throw new ArgumentOutOfRangeException(nameof(key)),
        };
        if (key is "straight-loft" or "three-section-loft")
            path = new([new(new LineSegment3d(new(7, 3, -5), new(7, 3, 20)))]);
        var result = BrepOperations.CreateCenterlineLoft(sections.Select(ToRecord).ToArray(), path, cap);
        var portable = JsonSerializer.Deserialize<CenterlineLoftRecordResult>(JsonSerializer.Serialize(result))!;
        portable.Body.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(portable.Body, validateTopology: true);
        var volume = cap ? body.GetVolume(1e-9) : 0;
        var expected = native[key];
        await SplineSpaceTests.Match([portable.WireCount, body.Faces.Length, body.Edges.Length, body.Vertices.Length,
            .. portable.SectionFractions], [expected[0], .. expected[2..]], key + " topology and stations");
        await Assert.That(body.IsManifoldSolid).IsEqualTo(cap);
        await Assert.That(volume).IsEqualTo(expected[1]).Within(2e-6 * Math.Max(1, Math.Abs(expected[1])));
        if (key != "bend-loft")
            return;
        await SplineSpaceTests.Match([body.Faces.Length, body.Edges.Length, body.Vertices.Length], native["bend-loft-ops"][1..],
            "native Ops topology");
        await Assert.That(volume).IsEqualTo(native["bend-loft-ops"][0]).Within(.0003);
        var exactVolume = Radius * Math.PI / 2 * 28 / 3;
        await Assert.That(volume).IsEqualTo(exactVolume).Within(exactVolume * Math.Pow(Math.PI / 180, 2) / 6);
        foreach (var point in BendCorners(1.5, Math.PI / 4))
            await Assert.That(body.ClosestPointTo(point)!.Value.Distance).IsLessThanOrEqualTo(12 * Math.Pow(Math.PI / 180, 2) / 8);
    }

    [Test]
    public async Task Should_match_the_portable_loft_refusals()
    {
        var native = await ReadNative();
        var first = ToRecord(BendSection(1, 0));
        var last = ToRecord(BendSection(2, Math.PI / 2));
        var good = ArcPath(Math.PI / 2);
        await SplineSpaceTests.Match([
            Refused(() => BrepOperations.CreateCenterlineLoft([first], good)),
            Refused(() => BrepOperations.CreateCenterlineLoft([first, last with { Curves = last.Curves.RemoveAt(0) }], good)),
            Refused(() => BrepOperations.CreateCenterlineLoft([first, last], ArcPath(1))),
            Refused(() => BrepOperations.CreateCenterlineLoft([first, last], new([]))),
        ], native["loft-refusals"], "loft admission");
    }

    [Test]
    public async Task Should_match_a_collinear_polynomial_section_paired_with_rational_weights()
    {
        var expected = (await ReadNative())["rational-strip"];
        var lower = BSplineCurve.FromControlNet(2, [new(0, 0, 0), new(1, 0, 0), new(2, 0, 0)], [0, 0, 0, 1, 1, 1]);
        var upper = BSplineCurve.FromControlNet(2, [new(0, 0, 10), new(1, 0, 10), new(2, 0, 10)],
            [0, 0, 0, 1, 1, 1], [1, .7, 1]);
        var result = BrepPrimitives.CreateCenterlineLoft([new(ZPlane(0), [lower]), new(ZPlane(10), [upper])],
            VerticalPath(), capEnds: false);
        var body = result.Body;
        await SplineSpaceTests.Match([result.WireCount, body.Faces.Length, body.Edges.Length, body.Vertices.Length,
            .. result.SectionFractions], expected, "rational section pairing");
        await Assert.That(body.ClosestPointTo(new(1, 0, 4))!.Value.Distance).IsLessThanOrEqualTo(1e-8);
    }

    private static RailLoftSection BendSection(double half, double radians)
    {
        var (sin, cos) = Math.SinCos(radians);
        return new(new(new(Radius * cos, Radius * sin, 0), new(-sin, cos, 0)), Wire(BendCorners(half, radians)));
    }

    private static Point3d[] BendCorners(double h, double radians)
    {
        var (s, c) = Math.SinCos(radians);
        return [new((Radius + h) * c, (Radius + h) * s, -h), new((Radius + h) * c, (Radius + h) * s, h),
            new((Radius - h) * c, (Radius - h) * s, h), new((Radius - h) * c, (Radius - h) * s, -h)];
    }

    private static RailLoftSection FlatSection(double h, double z) =>
        new(ZPlane(z), Wire([new(h, -h, z), new(h, h, z), new(-h, h, z), new(-h, -h, z)]));

    private static ImmutableArray<ICurve3d> Wire(Point3d[] points) =>
        [.. points.Select((p, i) => (ICurve3d)new LineSegment3d(p, points[(i + 1) % points.Length]))];

    private static RailLoftSectionRecord ToRecord(RailLoftSection section) => new(Write(section.Plane.Origin),
        new(section.Plane.Normal.X, section.Plane.Normal.Y, section.Plane.Normal.Z),
        [.. section.Curves.Select(CurveConverter.ToRecord)]);

    private static Coordinate3 Write(Point3d point) => new(point.X, point.Y, point.Z);
    private static double[] Values(Coordinate3 point) => [point.X, point.Y, point.Z];
    private static Plane3d About(double x) => new(new(x, 0, 1), Y);
    private static Plane3d ZPlane(double z) => new(new(0, 0, z), Z);
    private static SweepStationPath VerticalPath() => new([VerticalPiece(0, 10)]);
    private static SweepStationPiece VerticalPiece(double a, double b) => new(new LineSegment3d(new(0, 0, a), new(0, 0, b)));
    private static SweepStationPath ArcPath(double angle, double rise = 0) =>
        new([new(new SweepPathRotation(new(Radius, 0, 0), default, Z, angle), rise)]);

    private static double Refused(Action call)
    {
        try { call(); }
        catch (Exception error) when (error is ArgumentException or NotSupportedException) { return 1; }
        return 0;
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("centerline_lofts", "TEDTOOLKIT_CENTERLINE_LOFT_REFERENCE");
}
