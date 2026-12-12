using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests;

internal sealed class PortableProfileLoftTests
{
    private static readonly Coordinate3 Z = new(0, 0, 1);
    private static readonly Coordinate3 X = new(1, 0, 0);
    private static readonly Coordinate3 Y = new(0, 1, 0);

    [Test]
    [Arguments("uneven", 2)]
    [Arguments("merged", 1)]
    [Arguments("band", 2)]
    [Arguments("diamond", 1)]
    [Arguments("kink", 1)]
    [Arguments("rephased", 1)]
    [Arguments("near-knot", 1)]
    [Arguments("fixed-vertex-sheet", 1)]
    [Arguments("interior-pole", 1)]
    public async Task Should_trace_the_shared_skin_by_original_curve_spans(string key, int degree)
    {
        var sections = Profiles(key);
        var actual = BrepOperations.LoftSheet(sections, degree);
        var fixedVertex = key == "fixed-vertex-sheet";
        var native = await Native(fixedVertex ? "sheet-fixed-vertex" : "sheet-" + key);
        var body = await CompareBody(actual.Body, native, solid: false, checkMesh: fixedVertex || key == "interior-pole");
        var nativeSources = ReadSources(native);
        await Assert.That(actual.FaceSources.Length).IsEqualTo((int)native[6]);
        await Assert.That(actual.FaceSources.Length).IsEqualTo(actual.Body.Faces.Length);
        await Assert.That(actual.FaceSources.Select(from => Encode(from)).Order().SequenceEqual(nativeSources.Select(Encode).Order())).IsTrue();

        var perSection = sections[0].Length;
        foreach (var from in actual.FaceSources)
            await Assert.That(from.Select(index => index / perSection).Distinct().Count()).IsEqualTo(sections.Length);
        if (key == "uneven")
        {
            for (var i = 0; i < actual.FaceSources.Length; i++)
            {
                var column = actual.FaceSources[i][0];
                await Assert.That(actual.FaceSources[i].SequenceEqual([column, column + 2, column + 4])).IsTrue();
                var chart = body.GetFace(new(i)).Surface;
                await Assert.That(chart.ControlPoints.ToArray().Min(point => point.X)).IsEqualTo(5 * column).Within(1e-8);
                await Assert.That(chart.ControlPoints.ToArray().Max(point => point.X)).IsEqualTo(5 * (column + 1)).Within(1e-8);
            }
        }
        if (key == "merged")
            await Assert.That(actual.FaceSources.Single().SequenceEqual([0, 1, 2, 3])).IsTrue();
        if (key is "kink" or "near-knot")
            await Assert.That(actual.FaceSources.All(from => from.SequenceEqual([0, 1]))).IsTrue();
        if (fixedVertex)
            await CheckSingularTrims(actual.Body, count: 1);
        if (key == "interior-pole")
            await CheckSingularTrims(actual.Body, count: 2);

        static string Encode(IEnumerable<int> from) => string.Join(',', from);
    }

    [Test]
    [Arguments("square", 1, true)]
    [Arguments("circles", 1, true)]
    [Arguments("hollow", 1, true)]
    [Arguments("warped", 2, true)]
    [Arguments("open", 2, false)]
    [Arguments("unequal", 1, true)]
    [Arguments("fixed-vertex", 1, true)]
    public async Task Should_match_the_body_constructed_through_solidcore_sections(string key, int degree, bool capped)
    {
        var record = BrepOperations.Loft(Profiles(key), degree, capped);
        var native = await Native("loft-" + key);
        var body = await CompareBody(record, native, solid: capped, checkMesh: key is "square" or "hollow" or "fixed-vertex");
        if (key == "hollow")
        {
            await Assert.That(BrepOperations.Measure(record, 1e-8).Volume).IsEqualTo(320).Within(1e-7);
            await CheckRegion(body, new(5, 5, 2.5), isVoid: true);
            await CheckRegion(body, new(1, 5, 2.5), isVoid: false);
        }
        else if (key == "circles")
            await Assert.That(BrepOperations.Measure(record, 1e-8).Volume).IsEqualTo(490d * Math.PI / 3).Within(1e-6);
        else if (key == "fixed-vertex")
        {
            await Assert.That(body.GetVolume(1e-8)).IsEqualTo(10).Within(1e-8);
            await CheckSingularTrims(record, count: 2);
        }
    }

    [Test]
    public async Task Should_keep_a_joined_inner_wall_as_a_bounded_cavity()
    {
        var (profile, maps) = Stations("joined-hollow");
        var record = BrepOperations.SweepStations(profile.AsSpan(), maps, StationSweepEnds.Joined);
        var body = await CompareBody(record, await Native("station-joined-hollow"), solid: true, checkMesh: true);
        var expected = await Native("station-joined-hollow-regions");
        await Assert.That(record.Regions.Length).IsEqualTo((int)expected[0]);
        await Assert.That(record.Regions.Count(region => region.IsVoid)).IsEqualTo((int)expected[1]);
        await Assert.That(record.Shells.Length).IsEqualTo((int)expected[2]);
        var solid = await CheckRegion(body, new(4.5, 0, 0), isVoid: expected[3] == 0);
        var cavity = await CheckRegion(body, new(6, 0, 0), isVoid: expected[4] == 0);
        var exterior = await CheckRegion(body, default, isVoid: expected[5] == 0);
        await Assert.That(solid.Shells.Length).IsEqualTo(2);
        await Assert.That(cavity.IsExterior).IsFalse();
        await Assert.That(exterior.IsExterior).IsTrue();
    }

    [Test]
    public async Task Should_refuse_a_stationary_wall_and_a_point_sized_section()
    {
        await Assert.That((await Native("loft-fixed-edge")).Single()).IsEqualTo(-1);
        await Assert.That((await Native("loft-collapsed-rim")).Single()).IsEqualTo(-1);
        await Assert.That(() => BrepOperations.Loft(Profiles("fixed-edge"), 1)).Throws<InvalidOperationException>();
        await Assert.That(() => BrepOperations.Loft([[CircleSpline(3, 0)], [CircleSpline(0, 6)]], 1, capEnds: false))
            .Throws<ArgumentException>();
    }

    [Test]
    [Arguments("prism", StationSweepEnds.Capped)]
    [Arguments("scaled", StationSweepEnds.Capped)]
    [Arguments("shear", StationSweepEnds.Capped)]
    [Arguments("open", StationSweepEnds.Open)]
    [Arguments("joined", StationSweepEnds.Joined)]
    public async Task Should_match_affinely_placed_sections_and_the_requested_terminal_topology(string key, StationSweepEnds ends)
    {
        var (profile, maps) = Stations(key);
        var record = BrepOperations.SweepStations(profile.AsSpan(), maps, ends);
        var native = await Native("station-" + key);
        var body = await CompareBody(record, native, ends != StationSweepEnds.Open, checkMesh: key == "scaled");
        var volume = key switch { "prism" or "shear" => 40d, "scaled" => 280d / 3, _ => (double?)null };
        if (volume is { } expected)
            await Assert.That(BrepOperations.Measure(record, 1e-8).Volume).IsEqualTo(expected).Within(1e-7);
        if (key == "joined")
        {
            await CheckRegion(body, new(5, 0, 0), isVoid: false);
            await CheckRegion(body, default, isVoid: true);
        }
    }

    [Test]
    public async Task Should_refuse_invalid_sections_degrees_and_capping_conditions()
    {
        var native = await Native("loft-refusals");
        await Assert.That(native.Take(7).All(value => value == 1)).IsTrue();
        var merged = Profiles("merged");
        var uneven = Profiles("uneven");
        var gap = Profiles("uneven");
        gap[1] = gap[1].SetItem(1, new SegmentRecord(new(8, 8, 5), new(10, 3, 5)));
        await Assert.That(() => BrepOperations.LoftSheet(merged.AsSpan(0, 1), 1)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => BrepOperations.LoftSheet([merged[0], [merged[1][0]]], 1)).Throws<ArgumentException>();
        await Assert.That(() => BrepOperations.LoftSheet(merged, 0)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => BrepOperations.LoftSheet(merged, 4)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => BrepOperations.LoftSheet([[], []], 1)).Throws<ArgumentException>();
        await Assert.That(() => BrepOperations.LoftSheet(gap, 2)).Throws<ArgumentException>();
        await Assert.That(() => BrepOperations.Loft(uneven, 2)).Throws<ArgumentException>();
    }

    [Test]
    [Arguments("square", 2.5, 5d, 10d)]
    [Arguments("coplanar", 2d, 6d, 0d)]
    public async Task Should_sew_planar_loft_sides_and_caps_by_the_native_closure(string name, double inset, double size, double z)
    {
        var native = await SolidCoreReference.ReadObservations("planar_loft_current", "TEDTOOLKIT_PLANAR_LOFT_REFERENCE");
        var result = BrepOperations.Loft([Square(0, 0, 10, 0), Square(inset, inset, size, z)], 1);
        await CompareBody(result, native[name], solid: true, checkMesh: false);
        await Assert.That(result.Regions.Length).IsEqualTo(2);
        await Assert.That(result.Faces.All(face => face.Plane is not null)).IsTrue();
    }

    [Test]
    public async Task Should_refuse_an_unproved_station_or_an_open_join_and_honor_cancellation()
    {
        var native = await Native("station-refusals");
        await Assert.That(native.All(value => value == 1)).IsTrue();
        var (profile, maps) = Stations("prism");
        var identity = Transform3d.Identity;
        await Assert.That(() => BrepOperations.SweepStations(profile.AsSpan(), maps.AsSpan(0, 1), StationSweepEnds.Open))
            .Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => BrepOperations.SweepStations(profile.AsSpan(), [identity, Station(0, 0, 5)], StationSweepEnds.Open))
            .Throws<ArgumentException>();
        await Assert.That(() => BrepOperations.SweepStations(profile.AsSpan(), [identity, Station(1, 0, 1e9 + 1)], StationSweepEnds.Open))
            .Throws<ArgumentException>();
        await Assert.That(() => BrepOperations.SweepStations(profile.AsSpan(), [identity, Station(1e6, 0, 5)], StationSweepEnds.Open))
            .Throws<ArgumentException>();
        await Assert.That(() => BrepOperations.SweepStations(profile.AsSpan(), maps, StationSweepEnds.Joined)).Throws<InvalidOperationException>();
        await Assert.That(() => BrepOperations.SweepStations(profile.AsSpan(), maps, cancellationToken: new(true))).Throws<OperationCanceledException>();
    }

    private static async Task<Brep> CompareBody(BrepRecord record, double[] native, bool solid, bool checkMesh)
    {
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(body.IsManifoldSolid).IsEqualTo(solid);
        await Assert.That(record.Faces.Length).IsEqualTo((int)native[0]);
        await Assert.That(record.Edges.Length).IsEqualTo((int)native[1]);
        await Assert.That(record.Vertices.Length).IsEqualTo((int)native[2]);
        var offset = native.Length - 3 * record.Vertices.Length;
        var expectedVertices = Enumerable.Range(0, record.Vertices.Length).Select(i =>
            new Point3d(native[offset + 3 * i], native[offset + 3 * i + 1], native[offset + 3 * i + 2])).ToList();
        foreach (var vertex in record.Vertices)
        {
            var point = vertex.Point;
            var match = expectedVertices.FindIndex(witness => witness.OffsetFrom(new(point.X, point.Y, point.Z)).Length <= 1e-7);
            await Assert.That(match).IsGreaterThanOrEqualTo(0).Because($"the native vertices should include {point}");
            expectedVertices.RemoveAt(match);
        }
        var lamina = Enumerable.Range(0, record.Edges.Length).Count(i => body.IsLaminaEdge(new(i)));
        await Assert.That(lamina).IsEqualTo((int)native[3]);
        var measured = BrepOperations.Measure(record, 1e-8);
        await Assert.That(measured.SurfaceArea).IsEqualTo(native[4]).Within(Math.Max(1e-6, Math.Abs(native[4]) * 1e-7));
        await Assert.That(measured.Volume).IsEqualTo(native[5]).Within(Math.Max(1e-6, Math.Abs(native[5]) * 1e-7));
        if (checkMesh)
        {
            var mesh = solid ? BrepTessellator.Tessellate(record) : BrepTessellator.TessellateAll(record);
            await Assert.That(mesh.GetFacesWithTriangles(record.Faces.Length).All(face => face)).IsTrue();
            if (record.Loops.Any(loop => loop.Trims.Any(trim => trim.SingularVertex.HasValue)))
            {
                var area = mesh.Triangles.Sum(triangle =>
                {
                    var a = Position(triangle.A);
                    var b = Position(triangle.B);
                    var c = Position(triangle.C);
                    return .5 * b.OffsetFrom(a).Cross(c.OffsetFrom(a)).Length;
                });
                await Assert.That(area).IsEqualTo(native[4]).Within(1e-7);
            }

            Point3d Position(int index)
            {
                var point = mesh.Vertices[index];
                return new(point.X, point.Y, point.Z);
            }
        }
        return body;
    }

    private static async Task<double[]> Native(string key) => (await LoftCircleMatchingTests.ReadNative())["profile-" + key];

    private static async Task<BrepRegion> CheckRegion(Brep body, Point3d point, bool isVoid)
    {
        var id = body.ClassifyPoint(point).Region;
        await Assert.That(id.HasValue).IsTrue();
        var region = body.GetRegion(id!.Value);
        await Assert.That(region.IsVoid).IsEqualTo(isVoid);
        return region;
    }

    private static async Task CheckSingularTrims(BrepRecord record, int count)
    {
        var singular = record.Loops.SelectMany(loop => loop.Trims).Where(trim => trim.SingularVertex.HasValue).ToArray();
        await Assert.That(singular.Length).IsEqualTo(count);
        await Assert.That(singular.All(trim => record.Vertices[trim.SingularVertex!.Value].Point == default)).IsTrue();
    }

    private static int[][] ReadSources(double[] data)
    {
        var lists = new int[(int)data[6]][];
        var position = 7;
        for (var i = 0; i < lists.Length; i++)
        {
            var count = (int)data[position++];
            lists[i] = data.AsSpan(position, count).ToArray().Select(index => (int)index).ToArray();
            position += count;
        }
        return lists;
    }

    private static ImmutableArray<CurveRecord>[] Profiles(string key) => key switch
    {
        "uneven" or "open" => [Strip(0, 0, 0, 0), Strip(1, 6, 3, 5), Strip(0, 2, 0, 10)],
        "merged" => [Strip(0, 0, 0, 0), Strip(0, 0, 0, 5)],
        "band" => [Square(0, 0, 10, 0), Square(1, 1, 8, 5), Square(0, 0, 10, 10)],
        "diamond" => [Square(0, 0, 10, 0), Polygon([new(5, 0, 5), new(10, 5, 5), new(5, 10, 5), new(0, 5, 5)])],
        "kink" => [[Kink(0)], [Kink(5)]],
        "near-knot" => [[NearKnot(0, .5)], [NearKnot(5, .5005)]],
        "rephased" => [Square(0, 0, 10, 0), Polygon([new(10, 10, 6), new(10, 0, 6), new(0, 0, 6), new(0, 10, 6)])],
        "square" => [Square(0, 0, 10, 0), Square(2.5, 2.5, 5, 10)],
        "circles" => [[new CircleRecord(default, X, Y, 5)], [new CircleRecord(new(0, 0, 10), X, Y, 3)]],
        "hollow" => [Holed(0), Holed(5)],
        "warped" => [Square(0, 0, 10, 0), Polygon([new(0, 0, 5), new(10, 0, 6), new(10, 10, 5), new(0, 10, 6)]), Square(0, 0, 10, 10)],
        "unequal" => [Square(0, 0, 10, 0), Polygon([new(0, 0, 6), new(5, 0, 6), new(10, 0, 6), new(10, 10, 6), new(0, 10, 6)])],
        "fixed-vertex-sheet" => [[new SegmentRecord(default, new(4, 0, 0))], [new SegmentRecord(default, new(4, 0, 3))]],
        "interior-pole" => [[new SplineCurveRecord(1, [new(-4, 0, 0), default, new(4, 0, 0)], [0, 0, .5, 1, 1], [])],
            [new SplineCurveRecord(1, [new(-4, 0, -3), default, new(4, 0, 3)], [0, 0, .5, 1, 1], [])]],
        "fixed-vertex" => [Polygon([default, new(4, 0, 0), new(0, 3, 0)]), Polygon([default, new(4, 0, 3), new(0, 3, 2)])],
        "fixed-edge" => [Polygon([default, new(4, 0, 0), new(4, 3, 0), new(0, 3, 0)]),
            Polygon([default, new(4, 0, 0), new(4, 1.8, 2.4), new(0, 1.8, 2.4)])],
        _ => throw new ArgumentOutOfRangeException(nameof(key)),
    };

    private static (ImmutableArray<CurveRecord> Profile, Transform3d[] Maps) Stations(string key)
    {
        if (key is "joined" or "joined-hollow")
        {
            var profile = key == "joined" ? Polygon([new(4, 0, -1), new(6, 0, -1), new(6, 0, 1), new(4, 0, 1)]) :
                [.. Polygon([new(4, 0, -2), new(8, 0, -2), new(8, 0, 2), new(4, 0, 2)]),
                 .. Polygon([new(5, 0, -1), new(5, 0, 1), new(7, 0, 1), new(7, 0, -1)])];
            var maps = Enumerable.Range(0, 9).Select(i => i == 8 ? Transform3d.Identity :
                Transform3d.Identity.Rotate(new Vector3d(Z.X, Z.Y, Z.Z), Math.Tau * i / 8)).ToArray();
            return (profile, maps);
        }
        Transform3d[] stations = key switch
        {
            "scaled" => [Station(1, 0, 0), Station(1.5, 0, 5), Station(2, 0, 10)],
            "shear" => [Station(1, 0, 0), Station(1, .4, 4), Station(1, 1, 10)],
            _ => [Station(1, 0, 0), Station(1, 0, 5), Station(1, 0, 10)],
        };
        return (Square(-1, -1, 2, 0), stations);
    }

    private static Transform3d Station(double scale, double shear, double z) => new(new(0, 0, z), new(scale, 0, 0), new(shear, scale, 0), new(0, 0, 1));

    private static SplineCurveRecord Kink(double z) => new(1, [new(0, 0, z), new(3, 2, z), new(10, 0, z)], [3, 3, 4, 8, 8], []);

    private static SplineCurveRecord NearKnot(double z, double knot) => Kink(z) with { Knots = [0, 0, knot, 1, 1] };

    private static SplineCurveRecord CircleSpline(double r, double z)
    {
        var w = Math.Sqrt(.5);
        return new(2, [new(r, 0, z), new(r, r, z), new(0, r, z), new(-r, r, z), new(-r, 0, z),
            new(-r, -r, z), new(0, -r, z), new(r, -r, z), new(r, 0, z)],
            [0, 0, 0, .25, .25, .5, .5, .75, .75, 1, 1, 1], [1, w, 1, w, 1, w, 1, w, 1]);
    }

    private static ImmutableArray<CurveRecord> Strip(double a, double b, double c, double z) =>
        [new SegmentRecord(new(0, a, z), new(5, b, z)), new SegmentRecord(new(5, b, z), new(10, c, z))];

    private static ImmutableArray<CurveRecord> Holed(double z) => [.. Square(0, 0, 10, z),
        .. Polygon([new(2, 2, z), new(2, 8, z), new(8, 8, z), new(8, 2, z)])];

    private static ImmutableArray<CurveRecord> Square(double x, double y, double size, double z) =>
        Polygon([new(x, y, z), new(x + size, y, z), new(x + size, y + size, z), new(x, y + size, z)]);

    private static ImmutableArray<CurveRecord> Polygon(Coordinate3[] vertices) =>
        [.. vertices.Select((a, i) => new SegmentRecord(a, vertices[(i + 1) % vertices.Length]))];
}
