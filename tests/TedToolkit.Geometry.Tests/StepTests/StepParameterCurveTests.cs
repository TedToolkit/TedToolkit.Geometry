using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed partial class StepParameterCurveTests
{
    [Test]
    public async Task Should_keep_both_seam_curves_on_the_same_cylinder_surface()
    {
        var reader = Reader();
        var seam = (StepSurfaceCurve)reader.ReadCurve(31);
        var first = (StepParameterCurve)seam.Associations[0];
        var second = (StepParameterCurve)seam.Associations[1];
        var rust = await ReadRust();
        await Compare([(int)seam.Kind, (int)seam.PreferredRepresentation, ReferenceEquals(first.Surface, second.Surface) ? 1 : 0],
            rust["seam"], "seam kind, preferred representation and shared surface");
        await Assert.That(first.SurfaceId).IsEqualTo(10UL);
        await Assert.That(second.SurfaceId).IsEqualTo(10UL);
        await Assert.That(ReferenceEquals(first.Surface, reader.ReadSurface(10))).IsTrue();
        await Assert.That(ReferenceEquals(second.Surface, reader.ReadParameterCurve(30).Surface)).IsTrue();
        await Compare(Coordinates(seam.Evaluate(3)), rust["seam-spatial"], "spatial seam");
        await CompareCurve(first, rust["seam-1"], "first seam occurrence");
        await CompareCurve(second, rust["seam-2"], "second seam occurrence");
        await GeometryAssert.Close(second.Evaluate(2).X - first.Evaluate(2).X, Math.Tau, "seam separation");
        await Compare(Coordinates(first.EvaluateOnSurface(2)), Coordinates(seam.Evaluate(2)), "first seam lift");
        await Compare(Coordinates(second.EvaluateOnSurface(2)), Coordinates(seam.Evaluate(2)), "second seam lift");
        await AssertRecordMatches(second, new(0, 2));
    }

    [Test]
    public async Task Should_use_the_surface_chart_scale_for_each_axis_of_shared_planar_geometry()
    {
        var reader = Reader(120);
        var rust = await ReadRust();
        foreach (var id in new ulong[] { 45, 46, 47, 48, 50 })
        {
            var curve = reader.ReadParameterCurve(id);
            var key = $"pcurve-{id}";
            await CompareCurve(curve, rust[key], key, includeLift: id != 48);
        }

        var angle = Math.PI / 180;
        var cylindrical = reader.ReadParameterCurve(45);
        var planar = reader.ReadParameterCurve(46);
        var spherical = reader.ReadParameterCurve(47);
        var plain = reader.ReadParameterCurve(48);
        var cropped = reader.ReadParameterCurve(50);
        await Compare(UvJet(cylindrical, 2), [13 * angle, 127, 1.5 * angle, 50.8], "angle and length");
        await Compare(UvJet(planar, 2), [330.2, 127, 38.1, 50.8], "two lengths");
        await Compare(UvJet(spherical, 2), [13 * angle, 5 * angle, 1.5 * angle, 2 * angle], "two angles");
        await Compare(UvJet(plain, 2), [13, 5, 1.5, 2], "dimensionless spline parameters");
        await Compare(UvJet(cropped, 2), UvJet(cylindrical, 2), "rectangular trim inherits the basis units");
        await AssertRecordMatches(cylindrical, new(.25, 1.75));
    }

    [Test]
    public async Task Should_retain_surface_curve_subtypes_and_associations_in_source_order()
    {
        var reader = Reader(120);
        var rust = await ReadRust();
        var actual = new List<double>();
        foreach (var id in new ulong[] { 58, 59, 60 })
        {
            var source = (StepSurfaceCurve)reader.ReadCurve(id);
            actual.AddRange([(int)source.Kind, (int)source.PreferredRepresentation, source.Associations.Length]);
            actual.AddRange(source.Associations.Select(association => association is StepParameterCurve ? 1d : 0d));
        }
        await Compare(actual.ToArray(), rust["associations"], "subtypes and associated items");
        var bounded = (StepSurfaceCurve)reader.ReadCurve(60);
        await Assert.That(ReferenceEquals(bounded.Associations[0].Surface, bounded.Associations[1].Surface)).IsTrue();

        var sourceCurve = (StepSurfaceCurve)reader.ReadCurve(58);
        var authored = (StepParameterCurve)sourceCurve.Associations[0];
        await CompareCurve(authored, rust["imperial"], "imperial pcurve");
        await Compare(Coordinates(authored.EvaluateOnSurface(2)), [0, 25.4, 50.8], "imperial lift");
        await Compare(Coordinates(sourceCurve.Evaluate(2)), rust["imperial-spatial"], "authored spatial representation");
        await Compare(Coordinates(sourceCurve.EvaluateJet(2, SplineKnotSide.Right).FirstDerivative), [0, 0, 25.4], "3D curve speed");
    }

    [Test]
    public async Task Should_export_rational_and_reversed_parameter_splines_without_rescaling_their_domain()
    {
        var reader = Reader(120);
        var rust = await ReadRust();
        var rational = reader.ReadParameterCurve(66);
        var reversed = reader.ReadParameterCurve(69);
        await CompareCurve(rational, rust["pcurve-66"], "rational UV");
        await CompareCurve(reversed, rust["pcurve-69"], "reversed rational UV", reverse: true);

        await Assert.That(rational.ToSplineRecord(new(0, 1))).IsTypeOf<HomogeneousSplineCurve2dRecord>();
        await AssertRecordMatches(rational, new(.125, .875));
        await AssertRecordMatches(reversed, new(.375, .6875));
        Action outside = () => reversed.ToSplineRecord(new(0, 1));
        await Assert.That(outside).Throws<ArgumentOutOfRangeException>();

        var angular = reader.ReadParameterCurve(83);
        await CompareCurve(angular, rust["pcurve-83"], "circle in an equal-unit chart");
        Action exportAngular = () => angular.ToSplineRecord(new(0, Math.PI / 2));
        await Assert.That(exportAngular).Throws<NotSupportedException>();
    }

    [Test]
    public async Task Should_reject_invalid_association_cardinality_and_cyclic_geometry()
    {
        var reader = Reader(120);
        var rust = (await ReadRust())["errors"];
        await Assert.That(rust.All(value => value == 1)).IsTrue();
        Action mixedConic = () => reader.ReadParameterCurve(84);
        await Assert.That(mixedConic).Throws<NotSupportedException>();
        foreach (var id in new ulong[] { 87, 88, 89, 97 })
        {
            Action invalid = () => reader.ReadParameterCurve(id);
            await Assert.That(invalid).Throws<StepGeometryException>().Because($"invalid pcurve #{id}");
        }
        foreach (var id in new ulong[] { 90, 91, 95, 133 })
        {
            Action invalid = () => reader.ReadCurve(id);
            await Assert.That(invalid).Throws<StepGeometryException>().Because($"invalid associated curve #{id}");
        }
    }

    [Test]
    public async Task Should_write_polyline_and_parabolic_pcurves_with_their_original_parameters()
    {
        var reader = Reader(120);
        var rust = await ReadRust();
        var polyline = reader.ReadParameterCurve(123);
        var parabola = reader.ReadParameterCurve(126);
        await CompareCurve(polyline, rust["pcurve-123"], "planar polyline");
        await CompareCurve(parabola, rust["pcurve-126"], "planar parabola");
        await AssertRecordMatches(polyline, new(.25, 1.75));
        await AssertRecordMatches(parabola, new(-.5, 1.5));
        await Compare(UvJet(parabola, 1), [-12.7, -25.4, -25.4, -25.4], "signed focal distance");
    }

    [Test]
    public async Task Should_build_a_portable_face_with_step_parameter_curves_as_authored_trims()
    {
        var pane = """
            ISO-10303-21;DATA;
            #1=CARTESIAN_POINT('',(0.,0.,0.)); #2=CARTESIAN_POINT('',(2.,0.,0.));
            #3=CARTESIAN_POINT('',(2.,1.,0.)); #4=CARTESIAN_POINT('',(0.,1.,0.));
            #5=AXIS2_PLACEMENT_3D('',#1,$,$); #6=PLANE('',#5);
            #7=DIRECTION('',(1.,0.)); #8=DIRECTION('',(0.,1.)); #9=DIRECTION('',(-1.,0.)); #10=DIRECTION('',(0.,-1.));
            #11=VECTOR('',#7,2.); #12=VECTOR('',#8,1.); #13=VECTOR('',#9,2.); #14=VECTOR('',#10,1.);
            #15=LINE('',#1,#11); #16=LINE('',#2,#12); #17=LINE('',#3,#13); #18=LINE('',#4,#14);
            #21=CARTESIAN_POINT('',(0.,0.)); #22=CARTESIAN_POINT('',(2.,0.));
            #23=CARTESIAN_POINT('',(2.,1.)); #24=CARTESIAN_POINT('',(0.,1.));
            #25=LINE('',#21,#11); #26=LINE('',#22,#12); #27=LINE('',#23,#13); #28=LINE('',#24,#14);
            #30=(GEOMETRIC_REPRESENTATION_CONTEXT(2)PARAMETRIC_REPRESENTATION_CONTEXT()REPRESENTATION_CONTEXT('',''));
            #31=DEFINITIONAL_REPRESENTATION('',(#25),#30); #32=DEFINITIONAL_REPRESENTATION('',(#26),#30);
            #33=DEFINITIONAL_REPRESENTATION('',(#27),#30); #34=DEFINITIONAL_REPRESENTATION('',(#28),#30);
            #41=PCURVE('',#6,#31); #42=PCURVE('',#6,#32); #43=PCURVE('',#6,#33); #44=PCURVE('',#6,#34);
            #51=SURFACE_CURVE('',#15,(#41),.PCURVE_S1.); #52=SURFACE_CURVE('',#16,(#42),.PCURVE_S1.);
            #53=SURFACE_CURVE('',#17,(#43),.PCURVE_S1.); #54=SURFACE_CURVE('',#18,(#44),.PCURVE_S1.);
            ENDSEC;END-ISO-10303-21;
            """;
        var reader = new StepGeometryReader(StepPart21.Parse(pane));
        var surface = reader.ReadSurface(6);
        var vertices = new VertexRecord[4];
        var edges = new EdgeRecord[4];
        var uses = new ParameterLoopUse[4];
        for (var i = 0; i < edges.Length; i++)
        {
            var curve = (StepSurfaceCurve)reader.ReadCurve((ulong)(51 + i));
            var uv = (StepParameterCurve)curve.Associations.Single();
            var first = Coordinate(curve.Evaluate(0));
            var last = Coordinate(curve.Evaluate(1));
            vertices[i] = new(first, null);
            edges[i] = new(new SegmentRecord(first, last), 0, 1, i, (i + 1) % 4, false, null);
            uses[i] = new(i, AuthoredCurve: uv.ToSplineRecord(new(0, 1)));
        }
        var domain = new Bounds2d(0, 0, 2, 1);
        if (!BrepConverter.TryRecoverExactParameterLoop(surface, edges, uses, out var loop, faceDomain: domain))
            throw new InvalidOperationException("The authored STEP trims must produce an exact loop.");
        var plane = (PlanarSurfaceRecord)SurfaceConverter.ToRecord(surface);
        var record = new BrepRecord(BrepRecord.CurrentVersion, [.. vertices], [.. edges], [loop],
            [FaceRecord.FromPlane(plane, new(0, 0, 2, 1), [0])], [new([new(0, false)], [])], [new(true, false, [new(0, false)])]);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var json = JsonSerializer.Serialize(record);
        var restored = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(json)!, validateTopology: true);
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecord(restored))).IsEqualTo(json);
        await Assert.That(BrepOperations.Measure(record).SurfaceArea).IsEqualTo(2d).Within(1e-9);
        var mesh = BrepTessellator.TessellateAll(record, 8);
        await Assert.That(mesh.Triangles.Length).IsEqualTo(2);
        await Assert.That(mesh.EdgeVertices.All(indices => indices.Length == 2)).IsTrue();
    }

    private static async Task AssertRecordMatches(StepParameterCurve curve, ParameterInterval interval)
    {
        var restored = UvCurveConverter.ToKernel(curve.ToSplineRecord(interval));
        await Assert.That(restored.DomainStart).IsEqualTo(interval.Min);
        await Assert.That(restored.DomainEnd).IsEqualTo(interval.Max);
        foreach (var fraction in new[] { 0d, .25, .5, .75, 1d })
        {
            var t = interval.Min + fraction * interval.Length;
            await Compare(UvJet(restored, t), UvJet(curve, t), "portable UV curve");
        }
    }

    private static async Task CompareCurve(StepParameterCurve curve, double[] rust, string key,
        bool includeLift = true, bool reverse = false)
    {
        var stride = includeLift ? 6 : 3;
        for (var i = 0; i < rust.Length / stride; i++)
        {
            var t = reverse ? (i == 0 ? curve.DomainStart : curve.DomainEnd) : rust[i * stride];
            var uv = curve.Evaluate(t);
            await Compare([uv.X, uv.Y], rust.AsSpan(i * stride + 1, 2).ToArray(), key + " UV");
            if (includeLift)
                await Compare(Coordinates(curve.EvaluateOnSurface(t)), rust.AsSpan(i * stride + 3, 3).ToArray(), key + " lift");
        }
    }

    private static double[] UvJet(ICurve2d curve, double t)
    {
        var (point, derivative) = curve.EvaluateWithDerivative(t);
        return [point.X, point.Y, derivative.X, derivative.Y];
    }

    private static async Task Compare(double[] actual, double[] expected, string key)
    {
        await Assert.That(actual.Length).IsEqualTo(expected.Length).Because(key);
        for (var i = 0; i < actual.Length; i++)
            await GeometryAssert.Close(actual[i], expected[i], $"{key}, value {i}");
    }

    private static Coordinate3 Coordinate(Point3d point) => new(point.X, point.Y, point.Z);
    private static double[] Coordinates(Point3d point) => [point.X, point.Y, point.Z];
    private static double[] Coordinates(Vector3d vector) => [vector.X, vector.Y, vector.Z];

    private static StepGeometryReader Reader(ulong? contextId = null) =>
        new(StepPart21.Parse(File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "Reference", "step_pcurves.stp"))), contextId);

    private static Task<IReadOnlyDictionary<string, double[]>> ReadRust() =>
        SolidCoreReference.ReadObservations("step_pcurves", "TEDTOOLKIT_STEP_PCURVES_SOLIDCORE_REFERENCE");
}
