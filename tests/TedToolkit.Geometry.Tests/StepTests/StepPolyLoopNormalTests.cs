using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepPolyLoopNormalTests
{
    /// <summary>Applies the native raw-normal floor only to the implicit polygon plane.</summary>
    [Test]
    [Arguments("0.00002", "0.00002", false)]
    [Arguments("0.00006103515625", "0.000016384", false)]
    [Arguments("0.00004", "0.00004", true)]
    public async Task Should_apply_the_native_polygon_normal_floor_to_an_inferred_face(string u, string v, bool inferred)
    {
        // The two axis lengths in the middle row yield exactly 1e-9 in the native eight-station sum.
        var text = $$"""
            ISO-10303-21;HEADER;FILE_SCHEMA(('CONFIG_CONTROL_DESIGN'));ENDSEC;DATA;
            #6=FACE('',(#7));#7=FACE_OUTER_BOUND('',#8,.T.);#8=POLY_LOOP('',(#9,#10,#11));
            #9=CARTESIAN_POINT('',(0.,0.,0.));#10=CARTESIAN_POINT('',({{u}},0.,0.));#11=CARTESIAN_POINT('',(0.,{{v}},0.));
            #12=AXIS2_PLACEMENT_3D('',#9,$,$);#13=PLANE('',#12);#14=FACE_SURFACE('',(#7),#13,.T.);
            #30=(LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.));
            #31=UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.0000001),#30,'distance_accuracy_value','');
            #32=(GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#31))
                GLOBAL_UNIT_ASSIGNED_CONTEXT((#30)) REPRESENTATION_CONTEXT('',''));
            ENDSEC;END-ISO-10303-21;
            """;
        var exchange = StepPart21.Parse(text);
        var defaultReader = new StepGeometryReader(exchange);
        await Assert.That(() => defaultReader.ReadPlanarFace(14)).Throws<StepGeometryException>()
            .WithMessageMatching("*side of no length*");

        var reader = new StepGeometryReader(exchange, 32);
        await CheckTriangle(reader.ReadPlanarFace(14));
        if (inferred)
        {
            await CheckTriangle(reader.ReadPlanarFace(6));
            await CheckTriangle(reader.ReadBody(6).Single());
            return;
        }

        await Assert.That(() => reader.ReadPlanarFace(6)).Throws<StepGeometryException>()
            .WithMessageMatching("*#6*boundary does not span a plane*");
        await Assert.That(() => reader.ReadBody(6)).Throws<StepGeometryException>()
            .WithMessageMatching("*#6*boundary does not span a plane*");
    }

    /// <summary>Uses the first authored edge bound even when a later bound is marked outer.</summary>
    [Test]
    public async Task Should_test_the_first_authored_polygon_before_selecting_the_outer_bound()
    {
        const string text = """
            ISO-10303-21;HEADER;FILE_SCHEMA(('CONFIG_CONTROL_DESIGN'));ENDSEC;DATA;
            #6=FACE('',(#7,#12));#7=FACE_BOUND('',#8,.T.);#8=POLY_LOOP('',(#9,#10,#11));
            #9=CARTESIAN_POINT('',(1.,1.,0.));#10=CARTESIAN_POINT('',(1.,1.00002,0.));#11=CARTESIAN_POINT('',(1.00002,1.,0.));
            #12=FACE_OUTER_BOUND('',#13,.T.);#13=POLY_LOOP('',(#14,#15,#16,#17));
            #14=CARTESIAN_POINT('',(0.,0.,0.));#15=CARTESIAN_POINT('',(4.,0.,0.));
            #16=CARTESIAN_POINT('',(4.,4.,0.));#17=CARTESIAN_POINT('',(0.,4.,0.));
            #18=FACE('',(#12,#7));
            #30=(LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.));
            #31=UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.0000001),#30,'distance_accuracy_value','');
            #32=(GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#31))
                GLOBAL_UNIT_ASSIGNED_CONTEXT((#30)) REPRESENTATION_CONTEXT('',''));
            ENDSEC;END-ISO-10303-21;
            """;
        var reader = new StepGeometryReader(StepPart21.Parse(text), 32);
        await Assert.That(() => reader.ReadPlanarFace(6)).Throws<StepGeometryException>()
            .WithMessageMatching("*#6*boundary does not span a plane*");
        await Assert.That(() => reader.ReadBody(6)).Throws<StepGeometryException>()
            .WithMessageMatching("*#6*boundary does not span a plane*");
        foreach (var record in new[] { reader.ReadPlanarFace(18), reader.ReadBody(18).Single() })
        {
            record.ValidateTopology(requireMatchingTrimParameters: true);
            await Assert.That((record.Faces.Length, record.Edges.Length, record.Vertices.Length)).IsEqualTo((1, 7, 7));
            await Assert.That(record.Faces[0].Loops.Length).IsEqualTo(2);
        }
    }

    private static async Task CheckTriangle(BrepRecord record)
    {
        record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That((record.Faces.Length, record.Edges.Length, record.Vertices.Length)).IsEqualTo((1, 3, 3));
        await Assert.That(record.Faces[0].Plane).IsNotNull();
    }
}
