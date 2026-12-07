using System.Collections.Immutable;
using System.Text.Json.Nodes;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.CadIr;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class CadIrCylindricalNamedEllipseWriterTests
{
    private const string Prefix = "toolkit:cylinder-ellipse";
    private const double BodyTolerance = 2e-5;
    private const double EdgeTolerance = 8e-5;
    private const double FirstRuling = .2542555513181675;
    private const double LastRuling = .7500000000000001;
    private const double FirstV = .25175880139964196;
    private const double FirstAngle = 2.3599925884656283;
    private const double LastAngle = 3.923192718713960;
    private static readonly Coordinate3 Major = new(.7071067811865488, .7071067811865461, 0);
    private static readonly Coordinate3 Minor = new(-.7071067811865461, .7071067811865488, 0);
    private static readonly EllipseRecord LowerEllipse = new(new(-55.984720649826585, -35.9847206498266, 0),
        Major, Minor, 4.030500777801395, 3.9999999999999996);
    private static readonly EllipseRecord UpperEllipse = new(new(-52.48517410878961, -32.485174108789636, 40),
        Major, new(.7071067811865461, -.7071067811865488, 0), LowerEllipse.XRadius, LowerEllipse.YRadius);
    private static readonly CylinderSurfaceRecord Cylinder = new(new(
        new(-57.81005549679314, -37.81005549679314, -20.863672770880424),
        new(-.9961946980917455, 0, .08715574274765873),
        new(.007567436278487816, -.9962234400966147, .08649619246092882)), 3.9999999999999996);
    private static readonly ImmutableArray<double> QuadraticKnots = [0, 0, 0, 1, 1, 1];
    private static readonly ImmutableArray<double> QuarticKnots = [0, 0, 0, 0, 0, 1, 1, 1, 1, 1];

    /// <summary>Verifies that the archived cylindrical trim keeps its raw quartic stations and reads back on the original chart.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_promote_one_archived_ellipse_on_its_open_cylinder(bool separateBody)
    {
        var source = ArchivedCylinder();
        source.ValidateTopology(requireMatchingTrimParameters: true);
        var fallback = Model(Write(WithoutEllipses(source)));
        var output = Write(source);
        var emitted = Model(output);
        var carrier = Find(emitted, "edges", "edge#1")["carrier"]!;
        var geometry = Find(emitted, "curves", "curve#1")["geometry"]!;
        await Assert.That(geometry["kind"]!.GetValue<string>()).IsEqualTo("ellipse");
        await Assert.That(carrier["param_range"]![0]!.GetValue<double>()).IsEqualTo(FirstAngle).Within(2e-13);
        await Assert.That(carrier["param_range"]![1]!.GetValue<double>()).IsEqualTo(LastAngle).Within(2e-13);
        await Assert.That(JsonNode.DeepEquals(emitted["surfaces"], fallback["surfaces"])).IsTrue();
        await Assert.That(JsonNode.DeepEquals(emitted["coedges"], fallback["coedges"])).IsTrue();
        await Assert.That(JsonNode.DeepEquals(emitted["pcurves"], fallback["pcurves"])).IsTrue();
        var raw = Find(emitted, "pcurves", "pcurve#0.0.1")["geometry"]!;
        await Assert.That(raw["degree"]!.GetValue<int>()).IsEqualTo(4);
        await Assert.That(raw["knots"]!.AsArray().Select(knot => knot!.GetValue<double>()).SequenceEqual(QuarticKnots)).IsTrue();
        var rawLink = Find(emitted, "coedges", "coedge#0.0.1")["pcurves"]![0]!["parameter_range"]!;
        await Assert.That(rawLink[0]!.GetValue<double>()).IsEqualTo(0);
        await Assert.That(rawLink[1]!.GetValue<double>()).IsEqualTo(1);

        var restored = await ReadStrict(output, Prefix, separateBody ? 2 : 1);
        var restoredSpline = restored.Faces[0].Surface!;
        var sourceSpline = source.Faces[0].Surface!;
        await Assert.That(restoredSpline.KnotsU.SequenceEqual(sourceSpline.KnotsU)).IsTrue();
        await Assert.That(restoredSpline.KnotsV.SequenceEqual(sourceSpline.KnotsV)).IsTrue();
        await Assert.That(restoredSpline.Controls.SequenceEqual(sourceSpline.Controls)).IsTrue();
        await Assert.That(restoredSpline.Weights.SequenceEqual(sourceSpline.Weights)).IsTrue();

        var arcIndex = Enumerable.Range(0, restored.Edges.Length).Single(i => restored.Edges[i].Curve is EllipseRecord);
        var body = BrepConverter.ToKernel(restored, validateTopology: true);
        var face = body.GetFace(new(0));
        await Assert.That(face.Loops.Length).IsEqualTo(1);
        var ring = body.GetLoop(face.Loops[0]).Edges.ToArray();
        await Assert.That(ring.Length).IsEqualTo(4);
        var edge = body.GetEdge(new(arcIndex));
        var cylinder = (CylinderSurface3d)SurfaceConverter.ToKernel(Cylinder);
        for (var sample = 0; sample <= 64; sample++)
        {
            var angle = double.Lerp(FirstAngle, LastAngle, sample / 64d);
            var point = edge.Curve.Evaluate(angle);
            var offset = point.OffsetFrom(cylinder.Frame.Origin);
            await Assert.That(point.OffsetFrom(PhysicalEllipsePoint(angle)).Length).IsLessThan(1e-11);
            await Assert.That(point.Z).IsEqualTo(0).Within(1e-12);
            await Assert.That(offset.Cross(cylinder.Frame.ZAxis).Length).IsEqualTo(Cylinder.Radius).Within(1e-11);
        }
        foreach (var trim in ring)
        {
            var spatial = body.GetEdge(trim.Edge);
            for (var sample = 0; sample <= 64; sample++)
            {
                var station = spatial.Interval.Evaluate(sample / 64d);
                var uv = trim.ParameterCurve.Evaluate(station);
                var lifted = face.Surface.Evaluate(uv.X, uv.Y);
                await Assert.That(lifted.OffsetFrom(spatial.Curve.Evaluate(station)).Length).IsLessThanOrEqualTo(EdgeTolerance);
            }
        }

        byte[] Write(BrepRecord record) => separateBody
            ? CadIrGeometryWriter.WriteBodies([new(WithoutEllipses(source), "toolkit:prior-cylinder"), new(record, Prefix)], 1e-6)
            : CadIrGeometryWriter.WriteBody(record, Prefix);
    }

    /// <summary>Verifies that an interior quartic lift error leaves the original spline carrier and the emitted ring intact.</summary>
    [Test]
    public async Task Should_keep_the_spatial_spline_when_the_raw_pcurve_lifts_off_its_edge()
    {
        var body = ArchivedCylinder();
        var loop = body.Loops[0];
        var trim = loop.Trims[1];
        var raw = (HomogeneousSplineCurve2dRecord)trim.ParameterCurve;
        var at = raw.Controls[2];
        var wrong = raw with { Controls = raw.Controls.SetItem(2, at with { Numerator = at.Numerator with { Y = at.Numerator.Y + .01 } }) };
        body = body with { Loops = [loop with { Trims = loop.Trims.SetItem(1, trim with { ParameterCurve = wrong }) }] };

        await CheckFallback(body);
    }

    /// <summary>Verifies that two named ellipse requests on the same cylindrical ring publish their original spline carriers.</summary>
    [Test]
    public async Task Should_keep_both_spline_carriers_when_the_cylinder_ring_has_two_ellipse_requests()
    {
        var body = ArchivedCylinder();
        await CheckFallback(body with { Edges = body.Edges.SetItem(3, body.Edges[3] with { CurveLabel = UpperEllipse }) });
    }

    private static async Task CheckFallback(BrepRecord body)
    {
        var output = CadIrGeometryWriter.WriteBody(body, Prefix);
        var fallback = CadIrGeometryWriter.WriteBody(WithoutEllipses(body), Prefix);
        await Assert.That(output.SequenceEqual(fallback)).IsTrue();
        var restored = await ReadStrict(output, Prefix, 1);
        await Assert.That(restored.Edges.Count(edge => edge.Curve is EllipseRecord)).IsEqualTo(0);
    }

    private static async Task<BrepRecord> ReadStrict(byte[] bytes, string prefix, int regionCount)
    {
        var result = CadIrGeometryReader.ReadBodies(bytes);
        await Assert.That(result.Failures.Select(failure => failure.Message).ToArray()).IsEmpty();
        await Assert.That(result.Regions.Length).IsEqualTo(regionCount);
        var record = result.Regions.Single(region => region.BodyId == prefix + ":body#0").Record;
        record.ValidateTopology(requireMatchingTrimParameters: true);
        return record;
    }

    private static BrepRecord WithoutEllipses(BrepRecord body) => body with
    {
        Edges = [.. body.Edges.Select(edge => edge with { CurveLabel = null })],
    };

    private static Point3d PhysicalEllipsePoint(double angle)
    {
        var major = LowerEllipse.XRadius * Math.Cos(angle);
        var minor = LowerEllipse.YRadius * Math.Sin(angle);
        return new(LowerEllipse.Center.X + Major.X * major + Minor.X * minor,
            LowerEllipse.Center.Y + Major.Y * major + Minor.Y * minor, 0);
    }

    private static JsonObject Model(byte[] bytes) => JsonNode.Parse(bytes)!["model"]!.AsObject();

    private static JsonNode Find(JsonObject model, string table, string suffix) =>
        model[table]!.AsArray().Single(row => row!["id"]!.GetValue<string>() == Prefix + ":" + suffix)!;

    private static BrepRecord ArchivedCylinder()
    {
        // SolidCore kernel_cases/ladder/09-shells-and-offsets/014-drafted-box-with-rounds-shelled.bodies.json.gz.
        // Extract b7 face 6, edge order [8 reverse, 16, 12, 20] and vertex order [8, 9, 12, 13].
        // The original elliptic form and authored cylindrical UV curve have different rational bases.
        ImmutableArray<VertexRecord> vertices =
        [
            Vertex(-60, -36.015221207633004, -3.552713678800501e-15),
            Vertex(-56.50045345896304, -32.51567466659604, 40),
            Vertex(-56.015221207633004, -39.999999999999986, -3.552713678800501e-15),
            Vertex(-52.51567466659601, -36.50045345896302, 40),
        ];
        ImmutableArray<HomogeneousCoordinate3> cylinderControls =
        [
            new(new(-60.017624993208564, -36.03284620084159, -.20145459420992395), 1),
            new(new(-56.500453458962994, -32.51567466659604, 40.000000000000014), 1),
            new(new(-42.57842763807703, -28.382680926516592, .10072729710496925), .7097873355780223),
            new(new(-40.081983826014, -25.88623711445358, 28.635210639890087), .7097873355780223),
            new(new(-56.03284620084158, -40.01762499320857, -.2014545942099235), 1),
            new(new(-52.51567466659601, -36.50045345896302, 40.00000000000003), 1),
        ];
        var support = new SplineSurfaceRecord(2, 1, Cartesian(cylinderControls), QuadraticKnots,
            [FirstV, FirstV, LastRuling, LastRuling], [.. cylinderControls.Select(control => control.Weight)]);
        var face = new FaceRecord(support, [0], false, null)
        {
            SurfaceLabel = Cylinder,
            ModeledDomain = new(0, FirstV, 1, LastRuling),
        };
        ImmutableArray<EdgeRecord> edges =
        [
            Edge(new SegmentRecord(new(-61.794834289160136, -37.81005549679314, -20.515049799889788),
                new(-54.73565984889734, -30.750881056530343, 60.17168326662992)), FirstRuling, LastRuling, 0, 1),
            Edge(Arc(new(new(-59.99999999999997, -36.015221207633004, 0), 1),
                new(new(-42.58724013468136, -28.391493423120895, 0), .7097873355780229),
                new(new(-56.015221207633, -39.99999999999999, 0), 1)), 0, 1, 0, 2) with { CurveLabel = LowerEllipse },
            Edge(new SegmentRecord(new(-57.81005549679314, -41.79483428916012, -20.515049799889788),
                new(-50.750881056530346, -34.73565984889733, 60.17168326662992)), FirstRuling, LastRuling, 2, 3),
            Edge(Arc(new(new(-52.51567466659601, -36.50045345896302, 40), 1),
                new(new(-40.103306319587375, -25.907559608026958, 28.391493423120874), .7097873355780219),
                new(new(-56.500453458963, -32.51567466659604, 40), 1)), 0, 1, 3, 1),
        ];
        ImmutableArray<double> rulingKnots = [FirstRuling, FirstRuling, LastRuling, LastRuling];
        ImmutableArray<TrimRecord> trims =
        [
            new(0, null, true, new SplineCurve2dRecord(1,
                [new(-5.645607344243854e-17, .25425555131816757), new(-1.6653345369377348e-16, .75)], rulingKnots)),
            new(1, null, false, new HomogeneousSplineCurve2dRecord(4,
            [
                new(new(2.869944832562322e-16, .2542555513181672), .9999999999999988),
                new(new(.24999999999999897, .21585119260633637), .854893667789011),
                new(new(.4032624451926734, .20304973970239273), .8065248903853484),
                new(new(.6048936677890105, .21585119260633645), .8548936677890113),
                new(new(.9999999999999999, .2542555513181673), 1),
            ], QuarticKnots)),
            new(2, null, false, new SplineCurve2dRecord(1,
                [new(.9999999999999999, .25425555131816735), new(.9999999999999999, .7499999999999996)], rulingKnots)),
            new(3, null, false, new HomogeneousSplineCurve2dRecord(4,
            [
                new(new(.999999999999999, .749999999999999), .9999999999999991),
                new(new(.6048936677890101, .6396599826259884), .8548936677890101),
                new(new(.4032624451926731, .6028799768346518), .8065248903853484),
                new(new(.2499999999999991, .6396599826259887), .8548936677890104),
                new(new(-1.6653345369377346e-16, .7499999999999999), 1),
            ], QuarticKnots)),
        ];
        return new(BrepRecord.CurrentVersion, vertices, edges, [new(trims)], [face], [new([new(0, false)], [])],
            [new(true, false, [new(0, false)])]) { Tolerance = BodyTolerance };

        static VertexRecord Vertex(double x, double y, double z) => new(new(x, y, z), null) { Tolerance = EdgeTolerance };

        static EdgeRecord Edge(CurveRecord curve, double start, double end, int first, int last) =>
            new(curve, start, end, first, last, false, null) { Tolerance = EdgeTolerance };

        static SplineCurveRecord Arc(params HomogeneousCoordinate3[] controls) =>
            new(2, Cartesian([.. controls]), QuadraticKnots, [.. controls.Select(control => control.Weight)]);

        static ImmutableArray<Coordinate3> Cartesian(ImmutableArray<HomogeneousCoordinate3> controls) =>
            [.. controls.Select(control => new Coordinate3(control.Numerator.X / control.Weight, control.Numerator.Y / control.Weight,
                control.Numerator.Z / control.Weight))];
    }
}
