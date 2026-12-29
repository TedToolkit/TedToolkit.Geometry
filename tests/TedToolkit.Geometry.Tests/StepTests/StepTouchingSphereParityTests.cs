// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-step/src/topology_tests.rs:31933 and assembly_tests.rs::ball_with_pole_loop. See NOTICE.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepTouchingSphereParityTests
{
    // A topological point of contact adds no cut or cap to the sphere.
    [Test]
    [Arguments(-1d, 0d, 0d)]
    [Arguments(0d, 1d, 0d)]
    [Arguments(0d, -1d, 0d)]
    [Arguments(-.8660254037844386, 0d, .5)]
    [Arguments(.48, .6, .64)]
    [Arguments(0d, 0d, 1d)]
    [Arguments(0d, 0d, -1d)]
    public async Task Should_keep_the_whole_solid_when_a_separate_vertex_bound_touches_the_ball(double x, double y, double z)
    {
        const double radius = 5;
        var result = StepGeometryReader.ReadSolids(Exchange(radius, x, y, z, hole: false));
        await Assert.That(result.Failures.IsEmpty).IsTrue().Because(string.Join(" | ", result.Failures.Select(f => f.Message)));
        var record = result.Bodies.Single().Record;
        await CheckMeridian(record, radius);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        var volume = 4d / 3 * Math.PI * radius * radius * radius;
        var area = 4 * Math.PI * radius * radius;
        await Assert.That(Math.Abs(body.GetVolume(1e-9) - volume)).IsLessThan(1e-6 * volume);
        await Assert.That(Math.Abs(body.GetSurfaceArea(1e-9) - area)).IsLessThan(1e-6 * area);
    }

    [Test]
    [Arguments(0d, 1d, 0d, false)]
    [Arguments(0d, -1d, 0d, false)]
    [Arguments(-1d, 0d, 0d, false)]
    [Arguments(-.6, .8, 0d, false)]
    [Arguments(-.48, .6, .64, false)]
    [Arguments(0d, 1d, 0d, true)]
    [Arguments(0d, -1d, 0d, true)]
    [Arguments(-1d, 0d, 0d, true)]
    [Arguments(-.6, .8, 0d, true)]
    [Arguments(-.48, .6, .64, true)]
    public async Task Should_retain_the_sphere_axis_beside_a_point_or_a_circular_hole(double x, double y, double z, bool hole)
    {
        const double radius = 10.5;
        var sheet = new StepGeometryReader(Exchange(radius, x, y, z, hole), 30).ReadShell(21);
        await CheckMeridian(sheet, radius);
        await Assert.That(sheet.Edges.Length).IsEqualTo(hole ? 2 : 1);
    }

    private static async Task CheckMeridian(BrepRecord record, double radius)
    {
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var face = record.Faces.Single();
        var sphere = (SphereSurfaceRecord)face.SurfaceLabel!;
        await Assert.That(sphere.Frame.XAxis.X).IsEqualTo(1d).Within(1e-12);
        await Assert.That(sphere.Frame.YAxis.Y).IsEqualTo(1d).Within(1e-12);
        await Assert.That(sphere.Radius).IsEqualTo(radius).Within(1e-12);
        var trims = record.Loops[face.Loops[0]].Trims;
        var meridian = trims.Where(trim => trim.Edge.HasValue).ToArray();
        await Assert.That(meridian.Length).IsEqualTo(2);
        await Assert.That(meridian[0].Edge).IsEqualTo(meridian[1].Edge);
        await Assert.That(meridian[0].IsReversed).IsEqualTo(!meridian[1].IsReversed);
        var z = trims.Where(trim => trim.SingularVertex.HasValue)
            .Select(trim => record.Vertices[trim.SingularVertex!.Value].Point.Z).Order().ToArray();
        await Assert.That(z.Length).IsEqualTo(2);
        await Assert.That(z[0]).IsEqualTo(-radius).Within(1e-12);
        await Assert.That(z[1]).IsEqualTo(radius).Within(1e-12);
    }

    private static StepExchange Exchange(double radius, double x, double y, double z, bool hole)
    {
        var r = StepPart21Writer.FormatReal(radius);
        var extra = hole ? CircleBound() : VertexBound();
        var shell = hole ? "OPEN_SHELL" : "CLOSED_SHELL";
        var body = hole ? "SHELL_BASED_SURFACE_MODEL('ball',(#21))" : "MANIFOLD_SOLID_BREP('ball',#21)";
        var shape = hole ? "MANIFOLD_SURFACE_SHAPE_REPRESENTATION" : "ADVANCED_BREP_SHAPE_REPRESENTATION";
        return StepPart21.Parse($"""
            ISO-10303-21;
            HEADER;FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));ENDSEC;
            DATA;
            #1=CARTESIAN_POINT('',(0.,0.,0.));
            #2=DIRECTION('',(0.,0.,1.));
            #3=DIRECTION('',(1.,0.,0.));
            #4=DIRECTION('',(0.,1.,0.));
            #5=AXIS2_PLACEMENT_3D('',#1,#2,#3);
            #6=SPHERICAL_SURFACE('',#5,{r});
            #7=AXIS2_PLACEMENT_3D('',#1,#4,#2);
            #8=CIRCLE('',#7,{r});
            #9=CARTESIAN_POINT('',(0.,0.,{r}));
            #10=CARTESIAN_POINT('',(0.,0.,-{r}));
            #11=VERTEX_POINT('',#9);
            #12=VERTEX_POINT('',#10);
            #13=EDGE_CURVE('',#11,#12,#8,.T.);
            #14=ORIENTED_EDGE('',*,*,#13,.T.);
            #15=ORIENTED_EDGE('',*,*,#13,.F.);
            #16=EDGE_LOOP('',(#14,#15));
            #17=FACE_OUTER_BOUND('',#16,.T.);
            {extra}
            #20=ADVANCED_FACE('',(#17,#19),#6,.T.);
            #21={shell}('',(#20));
            #22={body};
            #26=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.));
            #27=(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.RADIAN.));
            #28=UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-7),#26,'distance_accuracy_value','');
            #30=(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#28))GLOBAL_UNIT_ASSIGNED_CONTEXT((#26,#27))REPRESENTATION_CONTEXT('',''));
            #31={shape}('',(#22),#30);
            ENDSEC;
            END-ISO-10303-21;
            """);

        string VertexBound()
        {
            var vertex = z == 1 ? 11 : z == -1 ? 12 : 36;
            return $"""
                #35=CARTESIAN_POINT('',({P(x * radius,y * radius,z * radius)}));
                #36=VERTEX_POINT('',#35);
                #18=VERTEX_LOOP('',#{vertex});
                #19=FACE_BOUND('',#18,.T.);
                """;
        }

        string CircleBound()
        {
            const double rim = 3;
            var h = Math.Sqrt(radius * radius - rim * rim);
            var radial = double.Hypot(x, y);
            var (a, b, c) = Math.Abs(z) < .5 ? (0d, 0d, 1d) : (y / radial, -x / radial, 0d);
            return $"""
                #35=CARTESIAN_POINT('',({P(h * x, h * y, h * z)}));
                #36=DIRECTION('',({P(x, y, z)}));
                #37=DIRECTION('',({P(a, b, c)}));
                #38=AXIS2_PLACEMENT_3D('',#35,#36,#37);
                #39=CIRCLE('',#38,3.);
                #40=CARTESIAN_POINT('',({P(h * x + rim * a, h * y + rim * b, h * z + rim * c)}));
                #41=VERTEX_POINT('',#40);
                #42=EDGE_CURVE('',#41,#41,#39,.T.);
                #43=ORIENTED_EDGE('',*,*,#42,.F.);
                #18=EDGE_LOOP('',(#43));
                #19=FACE_BOUND('',#18,.T.);
                """;
        }

        static string P(double first, double second, double third) =>
            $"{StepPart21Writer.FormatReal(first)},{StepPart21Writer.FormatReal(second)},{StepPart21Writer.FormatReal(third)}";
    }
}
