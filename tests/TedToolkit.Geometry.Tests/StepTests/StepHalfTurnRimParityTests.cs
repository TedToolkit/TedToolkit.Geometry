// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-step/src/topology_tests.rs::a_piece_half_way_round_the_axis_is_halved_for_its_arcs
// and a_piece_within_the_tolerance_of_half_a_turn_is_halved_for_its_arcs.

using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepHalfTurnRimParityTests
{
    [Test]
    public async Task Should_join_two_closed_cubic_rims_with_a_single_axial_seam()
    {
        // Each semicircle is the pinned rational cubic with weights 1, 1/3, 1/3, 1.
        // Supply its plane pcurve to retain the authored clock during STEP import.
        var sheet = ReadBand("""
            #10=CARTESIAN_POINT('',(1.,0.,0.));
            #11=CARTESIAN_POINT('',(1.,2.,0.));
            #12=CARTESIAN_POINT('',(-1.,2.,0.));
            #13=CARTESIAN_POINT('',(-1.,0.,0.));
            #14=CARTESIAN_POINT('',(-1.,-2.,0.));
            #15=CARTESIAN_POINT('',(1.,-2.,0.));
            #16=VERTEX_POINT('',#10);
            #17=(BOUNDED_CURVE() B_SPLINE_CURVE(3,(#10,#11,#12,#13,#14,#15,#10),.UNSPECIFIED.,.T.,.F.)
              B_SPLINE_CURVE_WITH_KNOTS((4,3,4),(0.,1.,2.),.UNSPECIFIED.) CURVE() GEOMETRIC_REPRESENTATION_ITEM()
              RATIONAL_B_SPLINE_CURVE((1.,0.3333333333333333,0.3333333333333333,1.,0.3333333333333333,0.3333333333333333,1.))
              REPRESENTATION_ITEM(''));
            #18=SURFACE_CURVE('',#17,(#39),.CURVE_3D.);
            #19=EDGE_CURVE('',#16,#16,#18,.T.);
            #20=ORIENTED_EDGE('',*,*,#19,.T.);
            #21=EDGE_LOOP('',(#20));
            #30=PLANE('',#5);
            #31=CARTESIAN_POINT('',(1.,0.));
            #32=CARTESIAN_POINT('',(1.,2.));
            #33=CARTESIAN_POINT('',(-1.,2.));
            #34=CARTESIAN_POINT('',(-1.,0.));
            #35=CARTESIAN_POINT('',(-1.,-2.));
            #36=CARTESIAN_POINT('',(1.,-2.));
            #37=(BOUNDED_CURVE() B_SPLINE_CURVE(3,(#31,#32,#33,#34,#35,#36,#31),.UNSPECIFIED.,.T.,.F.)
              B_SPLINE_CURVE_WITH_KNOTS((4,3,4),(0.,1.,2.),.UNSPECIFIED.) CURVE() GEOMETRIC_REPRESENTATION_ITEM()
              RATIONAL_B_SPLINE_CURVE((1.,0.3333333333333333,0.3333333333333333,1.,0.3333333333333333,0.3333333333333333,1.))
              REPRESENTATION_ITEM(''));
            #38=DEFINITIONAL_REPRESENTATION('',(#37),#91);
            #39=PCURVE('',#30,#38);
            """);

        var rim = sheet.Edges.Single(edge => edge.StartVertex == edge.EndVertex && edge.Curve is SplineCurveRecord { Degree: 3 });
        await Assert.That((rim.Start, rim.End)).IsEqualTo((0d, 2d));
        await Assert.That(((SplineCurveRecord)rim.Curve).Controls.Length).IsEqualTo(7);
        await CheckSeam(sheet, 3);
    }

    [Test]
    [Arguments(0d)]
    [Arguments(1e-9)]
    [Arguments(1e-4)]
    public async Task Should_clear_the_ruling_at_zero_when_the_trim_hull_approaches_the_axis(double shortfall)
    {
        // A vertical step at the far side blocks its own ruling. At pi - 1e-9
        // the adjacent span's hull clears the axis by just 5e-10 mm. Padding
        // that entire span by tol / clearance would wrongly block every ruling.
        // Vary Z so the reader must keep the spline on the cylinder.
        // Use a rational quadratic arc elevated to cubic in homogeneous XY.
        // Moving just the endpoint would put the 1e-4 control off the cylinder.
        var w = Math.Sin(.5 * shortfall);
        var h = Math.Cos(.5 * shortfall);
        var x = Math.Cos(shortfall);
        var y = Math.Sin(shortfall);
        var upperWeight = Real((1 + 2 * w) / 3);
        var lowerWeight = Real((1 - 2 * w) / 3);
        var sheet = ReadBand($"""
            #10=CARTESIAN_POINT('',(1.,0.,0.));
            #11=CARTESIAN_POINT('',(1.,{Real(2 * h / (1 + 2 * w))},0.1));
            #12=CARTESIAN_POINT('',({Real((-x + 2 * w) / (1 + 2 * w))},{Real((y + 2 * h) / (1 + 2 * w))},0.1));
            #13=CARTESIAN_POINT('',({Real(-x)},{Real(y)},0.));
            #14=CARTESIAN_POINT('',({Real(-x)},{Real(y)},1.));
            #15=CARTESIAN_POINT('',({Real((-x - 2 * w) / (1 - 2 * w))},{Real((y - 2 * h) / (1 - 2 * w))},1.));
            #16=CARTESIAN_POINT('',(1.,{Real(-2 * h / (1 - 2 * w))},0.));
            #17=VERTEX_POINT('',#10);
            #18=VERTEX_POINT('',#13);
            #19=VERTEX_POINT('',#14);
            #20=ORIENTED_EDGE('',*,*,#30,.T.);
            #21=EDGE_LOOP('',(#20,#22,#23));
            #22=ORIENTED_EDGE('',*,*,#31,.T.);
            #23=ORIENTED_EDGE('',*,*,#32,.T.);
            #24=(BOUNDED_CURVE() B_SPLINE_CURVE(3,(#10,#11,#12,#13),.UNSPECIFIED.,.F.,.F.)
              B_SPLINE_CURVE_WITH_KNOTS((4,4),(0.,1.),.UNSPECIFIED.) CURVE() GEOMETRIC_REPRESENTATION_ITEM()
              RATIONAL_B_SPLINE_CURVE((1.,{upperWeight},{upperWeight},1.)) REPRESENTATION_ITEM(''));
            #25=VECTOR('',#3,1.);
            #26=LINE('',#13,#25);
            #27=(BOUNDED_CURVE() B_SPLINE_CURVE(3,(#14,#15,#16,#10),.UNSPECIFIED.,.F.,.F.)
              B_SPLINE_CURVE_WITH_KNOTS((4,4),(0.,1.),.UNSPECIFIED.) CURVE() GEOMETRIC_REPRESENTATION_ITEM()
              RATIONAL_B_SPLINE_CURVE((1.,{lowerWeight},{lowerWeight},1.)) REPRESENTATION_ITEM(''));
            #30=EDGE_CURVE('',#17,#18,#24,.T.);
            #31=EDGE_CURVE('',#18,#19,#26,.T.);
            #32=EDGE_CURVE('',#19,#17,#27,.T.);
            """);
        await CheckSeam(sheet, 5);

        static string Real(double value) => StepPart21Writer.FormatReal(value);
    }

    private static async Task CheckSeam(BrepRecord sheet, int edges)
    {
        sheet.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(sheet.Edges.Length).IsEqualTo(edges);
        var loop = sheet.Loops[sheet.Faces.Single().Loops.Single()];
        var pair = loop.Trims.GroupBy(use => use.Edge).Single(group => group.Count() == 2);
        await Assert.That(pair.Count(use => use.IsReversed)).IsEqualTo(1);
        var seam = sheet.Edges[pair.Key!.Value];
        var a = sheet.Vertices[seam.StartVertex!.Value].Point;
        var b = sheet.Vertices[seam.EndVertex!.Value].Point;
        await Assert.That(a).IsEqualTo(new Coordinate3(1, 0, 0));
        await Assert.That(b).IsEqualTo(new Coordinate3(1, 0, 4));
    }

    private static BrepRecord ReadBand(string rim)
    {
        var file = StepPart21.Parse($"""
            ISO-10303-21;
            HEADER;FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));ENDSEC;
            DATA;
            #1=CARTESIAN_POINT('',(0.,0.,0.));
            #2=CARTESIAN_POINT('',(0.,0.,4.));
            #3=DIRECTION('',(0.,0.,1.));
            #4=DIRECTION('',(1.,0.,0.));
            #5=AXIS2_PLACEMENT_3D('',#1,#3,#4);
            #6=AXIS2_PLACEMENT_3D('',#2,#3,#4);
            #7=CYLINDRICAL_SURFACE('',#5,1.);
            {rim}
            #40=CARTESIAN_POINT('',(1.,0.,4.));
            #41=VERTEX_POINT('',#40);
            #42=CIRCLE('',#6,1.);
            #43=EDGE_CURVE('',#41,#41,#42,.T.);
            #44=ORIENTED_EDGE('',*,*,#43,.F.);
            #45=EDGE_LOOP('',(#44));
            #46=FACE_OUTER_BOUND('',#21,.T.);
            #47=FACE_BOUND('',#45,.T.);
            #48=ADVANCED_FACE('',(#46,#47),#7,.T.);
            #49=OPEN_SHELL('',(#48));
            #50=SHELL_BASED_SURFACE_MODEL('',(#49));
            #87=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.));
            #88=UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-6),#87,'distance_accuracy_value','');
            #90=(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#88))GLOBAL_UNIT_ASSIGNED_CONTEXT((#87))REPRESENTATION_CONTEXT('',''));
            #91=(GEOMETRIC_REPRESENTATION_CONTEXT(2)REPRESENTATION_CONTEXT('',''));
            ENDSEC;
            END-ISO-10303-21;
            """);
        return new StepGeometryReader(file, 90).ReadSurfaceModel(50).Single();
    }
}
