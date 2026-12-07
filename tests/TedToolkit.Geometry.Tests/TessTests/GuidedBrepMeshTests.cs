using System.Collections.Immutable;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class GuidedBrepMeshTests
{
    private const double SharedStation = 1.28;
    private const double EndpointGap = 1d / 1_048_576;
    private const double ShiftedEdgeStart = 1_073_741_824;
    private const double ShiftedGuideStation = ShiftedEdgeStart + 2.25;
    private static readonly ImmutableArray<double> EdgeKnots = [-3, -3, 5, 5];
    private static readonly ImmutableArray<double> UnitKnots = [0, 0, 1, 1];
    private static readonly BrepTessellationOptions Settings = new(.2) { IncludeCornerNormals = true };

    [Test]
    public async Task Should_embed_paths_on_two_faces_with_one_exact_shared_edge_index()
    {
        var native = await ReadNative();
        var record = Sheet(hinge: true, bend: 0);
        var guides = SharedGuides();
        var result = BrepTessellator.TessellateWithGuides(record, guides, Settings);
        var mesh = result.Mesh;
        var join = result.Paths[0][^1];
        var point = mesh.Vertices[join];
        var (areas, embedded) = Measure(result, guides, 2);
        await SplineSpaceTests.Match([.. areas, Value(embedded), Value(join == result.Paths[1][0]),
            mesh.EdgeVertices[1].Count(x => x == join), Value(result.Paths[0].Intersect(result.Paths[2]).Any()),
            point.X, point.Y, point.Z], native["shared"], "two faces share one canonical edge node");
        await SplineSpaceTests.Match(result.Paths.SelectMany(path => Xyz(mesh.Vertices[path[0]])
            .Concat(Xyz(mesh.Vertices[path[^1]]))).ToArray(), native["shared-guide-endpoints"], "native ordered endpoints");
        await Assert.That(mesh.EdgeFaces[1].Order().SequenceEqual(new[] { 0, 1 })).IsTrue();
        await Assert.That(mesh.Vertices.Count(vertex => vertex == point)).IsEqualTo(1);
        await Assert.That(mesh.CornerNormals.Length).IsEqualTo(mesh.Triangles.Length);
        var repeated = BrepTessellator.TessellateWithGuides(record, guides, Settings);
        await Assert.That(repeated.Mesh.Vertices.SequenceEqual(mesh.Vertices) && repeated.Mesh.Triangles.SequenceEqual(mesh.Triangles)).IsTrue();
    }

    [Test]
    public async Task Should_lift_the_guide_to_the_curved_support_and_check_the_resulting_cells()
    {
        var native = await ReadNative();
        var record = Sheet(hinge: false, bend: .4);
        BrepMeshGuide[] guides = [Guide(0, Edge(0, -1), Chart(.625, .5), Edge(2, -1))];
        var result = BrepTessellator.TessellateWithGuides(record, guides, Settings);
        var path = result.Paths[0];
        var mesh = result.Mesh;
        var (_, embedded) = Measure(result, guides, 1);
        var lifted = new Coordinate3(.625, .5, .125);
        await SplineSpaceTests.Match([Value(embedded), Value(path.Any(id => mesh.Vertices[id] == lifted)),
            .. Xyz(mesh.Vertices[path[0]]), .. Xyz(mesh.Vertices[path[^1]])], native["curved"], "native bilinear guide");
        foreach (var point in path.Select(id => mesh.Vertices[id]))
            await Assert.That(point.Z).IsEqualTo(.4 * point.X * point.Y).Within(1e-12);
        var finer = new BrepTessellationOptions(1e-5);
        Action limit = () => _ = BrepTessellator.TessellateWithGuides(record, guides, finer);
        await Assert.That(limit).Throws<NotSupportedException>().WithMessageMatching("*further model-space facet refinement*");
    }

    /// <summary>Verifies that a wide chart with near-degenerate raw derivatives is checked by full chord departure.</summary>
    [Test]
    public async Task Should_require_refinement_when_wide_chart_derivatives_fall_below_the_normal_cutoff()
    {
        const double wideDomain = 1_048_576;
        BrepMeshGuide[] guides = [Guide(0, Edge(0, -3), Edge(1, 5))];
        var settings = new BrepTessellationOptions(.02);
        var regularChart = Sheet(hinge: false, bend: 0, topCornerOffset: 1);
        var wideChart = Sheet(hinge: false, bend: 0, topCornerOffset: 1, chartScale: wideDomain);

        // The bilinear map (s, t) -> (s * (1 + t), t, 0) stays planar. Its diagonal's
        // midpoint leaves the straight chord by 0.25, wholly within the plane.
        var regular = BrepTessellator.TessellateWithGuides(regularChart, guides, settings);
        var path = regular.Paths.Single();
        await Assert.That(regular.Mesh.Vertices[path[0]]).IsEqualTo(new Coordinate3(0, 0, 0));
        await Assert.That(regular.Mesh.Vertices[path[^1]]).IsEqualTo(new Coordinate3(2, 1, 0));

        await Assert.That(() => BrepTessellator.TessellateWithGuides(wideChart, guides, settings))
            .Throws<NotSupportedException>().WithMessageMatching("*further model-space facet refinement*");
    }

    [Test]
    public async Task Should_match_native_refusals_for_stations_that_cannot_be_shared_or_embedded()
    {
        var native = await ReadNative();
        var record = Sheet(hinge: true, bend: 0);
        var first = record.Loops[0].Trims[0] with
        {
            ParameterCurve = new HomogeneousSplineCurve2dRecord(1, [new(new(0, 0), 1), new(new(1, 0), 1)], EdgeKnots),
        };
        var rational = record with { Loops = record.Loops.SetItem(0, record.Loops[0] with { Trims = record.Loops[0].Trims.SetItem(0, first) }) };
        await SplineSpaceTests.Match([
            Refuses(record, [Guide(0, Chart(0, .5), Chart(.7, .4))]),
            Refuses(record, [Guide(0, Edge(5, SharedStation), Chart(.7, .4))]),
            Refuses(record, [Guide(0, Edge(1, 5.5), Chart(.7, .4))]),
            Refuses(record, [Guide(0, Chart(.5, .5), Chart(.5, .5))]),
            Refuses(rational, []),
        ], native["refusals"], "native invalid guides");

        var result = BrepTessellator.TessellateWithGuides(record, [], Settings);
        var (areas, _) = Measure(result, [], 2);
        await SplineSpaceTests.Match([.. areas, result.Paths.Length], native["no-guides"], "zero guide paths");

        static double Refuses(BrepRecord source, ReadOnlySpan<BrepMeshGuide> guides)
        {
            try
            {
                _ = BrepTessellator.TessellateWithGuides(source, guides, Settings);
                return 0;
            }
            catch (NotSupportedException)
            {
                return 1;
            }
        }
    }

    /// <summary>Checks exact model-space station admission on both directions of a shared sampled edge.</summary>
    [Test]
    [Arguments(0)]
    [Arguments(1)]
    public async Task Should_refuse_a_requested_station_with_only_an_approximate_chord_sample(int face)
    {
        var record = HingeWithTolerantEndpoint();
        var settings = new BrepTessellationOptions(.2, maximumEdgeLength: .75);
        var unmarked = BrepTessellator.TessellateWithGuides(record, [], settings).Mesh;
        var stations = unmarked.EdgeVertices[1].Select(id => unmarked.Vertices[id]).ToArray();

        // The side limit splits the shared unit segment evenly between its stored vertices.
        await Assert.That(stations.Count(point => point == new Coordinate3(1, .5 + EndpointGap / 2, 0))).IsEqualTo(1);
        await Assert.That(stations.Contains(new Coordinate3(1, .5, 0))).IsFalse();

        BrepMeshGuide[] guides = [Guide(face, Edge(1, .5), Chart(.625, .375))];
        await Assert.That(() => BrepTessellator.TessellateWithGuides(record, guides, settings))
            .Throws<NotSupportedException>().WithMessageMatching("*exact modeled edge or endpoint position*");
    }

    /// <summary>Checks the recorded endpoint and a newly sampled interior station on both shared coedges.</summary>
    [Test]
    public async Task Should_keep_the_stored_endpoint_and_exact_new_edge_station_for_both_coedges()
    {
        var record = HingeWithTolerantEndpoint();
        var settings = new BrepTessellationOptions(.2, maximumEdgeLength: .75);
        BrepMeshGuide[] guides =
        [
            Guide(0, Edge(1, 0), Chart(.625, .125), Edge(1, .375)),
            Guide(1, Edge(1, 0), Chart(.375, .125), Edge(1, .375)),
        ];
        var result = BrepTessellator.TessellateWithGuides(record, guides, settings);
        var first = result.Paths[0];
        var second = result.Paths[1];
        var mesh = result.Mesh;

        await Assert.That(first[0]).IsEqualTo(second[0]);
        await Assert.That(first[^1]).IsEqualTo(second[^1]);
        await Assert.That(mesh.Vertices[first[0]]).IsEqualTo(new Coordinate3(1, EndpointGap, 0));
        await Assert.That(mesh.Vertices[first[^1]]).IsEqualTo(new Coordinate3(1, .375, 0));
        await Assert.That(mesh.EdgeVertices[1].Count(id => id == first[^1])).IsEqualTo(1);
        await Assert.That(mesh.EdgeVertices[1].Any(id => mesh.Vertices[id] == new Coordinate3(1, .5 + EndpointGap / 2, 0))).IsTrue();
        await Assert.That(Measure(result, guides, 2).Embedded).IsTrue();
    }

    /// <summary>Checks the emitted crossing for both intrinsic and reversed authored UV trim stations.</summary>
    [Test]
    [Arguments(0, false, 0d, .390625)]
    [Arguments(0, false, .5, .375)]
    [Arguments(1, true, .5, .375)]
    public async Task Should_embed_guides_using_the_clamped_authored_edge_parameter(int face, bool bounded, double inset,
        double expectedCrossing)
    {
        var record = HingeWithShiftedTrim(face, bounded, inset);
        var guides = ShiftedTrimGuides(face);
        var result = BrepTessellator.TessellateWithGuides(record, guides, new(.02));
        var mesh = result.Mesh;
        var edgeStation = result.Paths[0][^1];
        var intersection = result.Paths[0].Intersect(result.Paths[1]).Single();
        var point = mesh.Vertices[intersection];
        var expected = face == 0 ? new Coordinate3(.5, expectedCrossing, 0) : new Coordinate3(1, expectedCrossing, .5);

        await Assert.That(point.X).IsEqualTo(expected.X).Within(1e-12);
        await Assert.That(point.Y).IsEqualTo(expected.Y).Within(1e-12);
        await Assert.That(point.Z).IsEqualTo(expected.Z).Within(1e-12);
        await Assert.That(edgeStation).IsEqualTo(result.Paths[2][0]);
        await Assert.That(mesh.Vertices[edgeStation]).IsEqualTo(new Coordinate3(1, .28125, 0));
        await Assert.That(mesh.EdgeVertices[1].Count(id => id == edgeStation)).IsEqualTo(1);
        await Assert.That(Measure(result, guides, 2).Embedded).IsTrue();
    }

    /// <summary>Checks both the authored trim span and its model-space lift before publishing guide paths.</summary>
    [Test]
    [Arguments(0, .5, .001, "*off the edge*")]
    [Arguments(1, 1.25, .02, "*UV trim spans*")]
    public async Task Should_refuse_an_out_of_range_or_off_edge_authored_uv_trim(int face, double inset, double chord,
        string expectedError)
    {
        var record = HingeWithShiftedTrim(face, bounded: false, inset);
        var guides = ShiftedTrimGuides(face);
        await Assert.That(() => BrepTessellator.TessellateWithGuides(record, guides, new(chord)))
            .Throws<NotSupportedException>().WithMessageMatching(expectedError);
    }

    private static (double[] Areas, bool Embedded) Measure(GuidedBrepMesh result, BrepMeshGuide[] guides, int faces)
    {
        var area = new double[faces];
        var sides = new HashSet<(int A, int B, int Face)>();
        var mesh = result.Mesh;
        foreach (var (a, b, c, face) in mesh.Triangles)
        {
            area[face] += .5 * Point(mesh.Vertices[b]).OffsetFrom(Point(mesh.Vertices[a]))
                .Cross(Point(mesh.Vertices[c]).OffsetFrom(Point(mesh.Vertices[a]))).Length;
            sides.Add(Side(a, b, face));
            sides.Add(Side(b, c, face));
            sides.Add(Side(c, a, face));
        }
        var embedded = result.Paths.Select((path, index) => path.Zip(path.Skip(1),
            (a, b) => Side(a, b, guides[index].Face.Index))).SelectMany(path => path).All(sides.Contains);
        return (area, embedded);

        static (int A, int B, int Face) Side(int a, int b, int face) => (Math.Min(a, b), Math.Max(a, b), face);
        static Point3d Point(Coordinate3 point) => new(point.X, point.Y, point.Z);
    }

    private static BrepMeshGuide[] SharedGuides() =>
        [Guide(0, Edge(3, 1), Edge(1, SharedStation)),
            Guide(1, Edge(1, SharedStation), Chart(.62, .68), Edge(5, 3)),
            Guide(0, Edge(0, 1), Edge(2, 1))];

    private static BrepMeshGuide Guide(int face, params BrepMeshGuidePoint[] points) => new(new(face), [.. points]);

    private static BrepMeshGuidePoint Chart(double u, double v) => new BrepMeshGuidePoint.Surface(new(u, v));

    private static BrepMeshGuidePoint Edge(int edge, double parameter) => new BrepMeshGuidePoint.Edge(new(edge), parameter);

    private static double[] Xyz(Coordinate3 point) => [point.X, point.Y, point.Z];

    private static double Value(bool value) => value ? 1 : 0;

    private static BrepRecord Sheet(bool hinge, double bend, double topCornerOffset = 0, double chartScale = 1)
    {
        var points = new List<Coordinate3> { new(0, 0, 0), new(1, 0, 0), new(1 + topCornerOffset, 1, bend), new(0, 1, 0) };
        var endpoints = new List<(int Start, int End)> { (0, 1), (1, 2), (2, 3), (3, 0) };
        var faces = new List<(int[] Edges, int[] Controls)> { ([0, 1, 2, 3], [0, 3, 1, 2]) };
        if (hinge)
        {
            points.AddRange([new(1, 0, 1), new(1, 1, 1)]);
            endpoints.AddRange([(1, 4), (4, 5), (5, 2)]);
            faces.Add(([4, 5, 6, 1], [1, 2, 4, 5]));
        }
        var corner = new[]
        {
            new Coordinate2(0, 0), new Coordinate2(chartScale, 0),
            new Coordinate2(chartScale, chartScale), new Coordinate2(0, chartScale),
        };
        ImmutableArray<double> chartKnots = chartScale == 1 ? UnitKnots : [0, 0, chartScale, chartScale];
        var edges = endpoints.Select(end => new EdgeRecord(new SplineCurveRecord(1, [points[end.Start], points[end.End]], EdgeKnots, []),
            -3, 5, end.Start, end.End, false, null)).ToImmutableArray();
        var loops = faces.Select((face, i) => new LoopRecord(
            [.. face.Edges.Select((edge, side) =>
            {
                var reverse = i == 1 && side == 3;
                var a = corner[side];
                var b = corner[(side + 1) % 4];
                return new TrimRecord(edge, null, reverse, new SplineCurve2dRecord(1, reverse ? [b, a] : [a, b], EdgeKnots));
            })])).ToImmutableArray();
        var faceRecords = faces.Select((face, i) => new FaceRecord(new(1, 1, [.. face.Controls.Select(id => points[id])],
            chartKnots, chartKnots, []), [i], false, null)).ToImmutableArray();
        return new(BrepRecord.CurrentVersion, [.. points.Select(point => new VertexRecord(point, null))], edges, loops, faceRecords,
            [new([.. Enumerable.Range(0, faces.Count).Select(i => new FaceUseRecord(i, false))], [])],
            [new(true, false, [new(0, false)])]);
    }

    private static BrepRecord HingeWithTolerantEndpoint()
    {
        var source = Sheet(hinge: true, bend: 0);
        var vertex = source.Vertices[1] with { Point = new(1, EndpointGap, 0), Tolerance = 8 * EndpointGap };
        var edge = source.Edges[1] with
        {
            Curve = new SegmentRecord(source.Vertices[1].Point, source.Vertices[2].Point),
            Start = 0,
            End = 1,
        };
        return source with
        {
            Tolerance = 8 * EndpointGap,
            Vertices = source.Vertices.SetItem(1, vertex),
            Edges = source.Edges.SetItem(1, edge),
            Loops = source.Loops.SetItem(0, WithUnitParameter(source.Loops[0], 1))
                .SetItem(1, WithUnitParameter(source.Loops[1], 3)),
        };

        static LoopRecord WithUnitParameter(LoopRecord loop, int index)
        {
            var trim = loop.Trims[index];
            var curve = (SplineCurve2dRecord)trim.ParameterCurve;
            return loop with { Trims = loop.Trims.SetItem(index, trim with { ParameterCurve = curve with { Knots = UnitKnots } }) };
        }
    }

    private static BrepMeshGuide[] ShiftedTrimGuides(int face) =>
        [Guide(face, Edge(face == 0 ? 3 : 5, 1), Edge(1, ShiftedGuideStation)),
            Guide(face, Chart(.5, .125), Chart(.5, .875)),
            Guide(1 - face, Edge(1, ShiftedGuideStation), Chart(.625, .75))];

    private static BrepRecord HingeWithShiftedTrim(int face, bool bounded, double inset)
    {
        var source = Sheet(hinge: true, bend: 0);
        const double end = ShiftedEdgeStart + 8;
        var spatial = (SplineCurveRecord)source.Edges[1].Curve;
        var edge = source.Edges[1] with
        {
            Curve = spatial with { Knots = ShiftedKnots(ShiftedEdgeStart, end) },
            Start = ShiftedEdgeStart,
            End = end,
        };
        return source with
        {
            Edges = source.Edges.SetItem(1, edge),
            Loops = [WithShiftedTrim(0, 1), WithShiftedTrim(1, 3)],
        };

        LoopRecord WithShiftedTrim(int loopIndex, int trimIndex)
        {
            var loop = source.Loops[loopIndex];
            var trim = loop.Trims[trimIndex];
            var curve = (SplineCurve2dRecord)trim.ParameterCurve;
            var shift = loopIndex == face ? inset : 0;
            var low = ShiftedEdgeStart + shift;
            var high = end - shift;
            // Move both limits inwards so the model edge ends clamp at the exact chart corners.
            // At t=T+2.25, the unit-side address is .28125 on [T,T+8], and .25 on [T+.5,T+7.5].
            if (loopIndex == face && bounded)
            {
                var half = (high - low) / 2;
                var a = curve.Controls[0];
                var b = curve.Controls[1];
                var before = new Coordinate2(a.X + (a.X - b.X) / 2, a.Y + (a.Y - b.Y) / 2);
                var after = new Coordinate2(b.X + (b.X - a.X) / 2, b.Y + (b.Y - a.Y) / 2);
                curve = curve with { Controls = [before, after], Knots = ShiftedKnots(low - half, high + half) };
                trim = trim with { ParameterInterval = new(low, high) };
            }
            else
                curve = curve with { Knots = ShiftedKnots(low, high) };
            return loop with { Trims = loop.Trims.SetItem(trimIndex, trim with { ParameterCurve = curve }) };
        }

        static ImmutableArray<double> ShiftedKnots(double low, double high) => [low, low, high, high];
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("guided_brep_mesh", "TEDTOOLKIT_GUIDED_BREP_MESH_REFERENCE");
}
