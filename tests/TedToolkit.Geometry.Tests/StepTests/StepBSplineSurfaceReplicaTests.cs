// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the rational carrier in solidcore-step/src/geom_tests.rs::bspline_surfaces
// and the B-spline branch of read.rs::replicate_surface.

using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepBSplineSurfaceReplicaTests
{
    private const double MillimetersPerInch = 25.4;

    private const string Base = """
        #2=DIRECTION('',(0.,0.,1.));
        #3=DIRECTION('',(1.,0.,0.));
        #5=DIRECTION('',(0.,1.,0.));
        #6=DIRECTION('',(0.,-1.,0.));
        #20=CARTESIAN_POINT('',(5.,-1.,2.));
        #100=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.));
        #101=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(25.4),#100);
        #102=(CONVERSION_BASED_UNIT('inch',#101)LENGTH_UNIT()NAMED_UNIT(*));
        #103=(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.RADIAN.));
        #104=PLANE_ANGLE_MEASURE_WITH_UNIT(PLANE_ANGLE_MEASURE(0.017453292519943295),#103);
        #105=(CONVERSION_BASED_UNIT('degree',#104)NAMED_UNIT(*)PLANE_ANGLE_UNIT());
        #120=(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNIT_ASSIGNED_CONTEXT((#102,#105))REPRESENTATION_CONTEXT('',''));
        """;

    private const string RationalPatch = """
        #10=CARTESIAN_POINT('',(0.,0.,0.));
        #11=CARTESIAN_POINT('',(0.,1.,0.));
        #12=CARTESIAN_POINT('',(1.,0.,0.));
        #13=CARTESIAN_POINT('',(1.,1.,1.));
        #14=(BOUNDED_SURFACE() B_SPLINE_SURFACE(1,1,((#10,#11),(#12,#13)),.UNSPECIFIED.,.F.,.F.,.F.)
            B_SPLINE_SURFACE_WITH_KNOTS((1,1,1,1),(1,1,1,1),(-2.,2.,6.,10.),(-5.,-3.,3.,8.),.UNSPECIFIED.)
            GEOMETRIC_REPRESENTATION_ITEM() RATIONAL_B_SPLINE_SURFACE(((1.,1.),(1.,2.))) REPRESENTATION_ITEM('') SURFACE());
        #15=SURFACE_REPLICA('',#14,#21);
        """;

    /// <summary>Moves the rational net and retains exterior knots, exact weights and dimensionless parameter curves.</summary>
    [Test]
    public async Task Should_move_the_rational_net_without_rescaling_its_parameter_chart()
    {
        var reader = Read($"""
            {RationalPatch}
            #21=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',#5,$,#20,2.,#2);
            #30=CARTESIAN_POINT('',(4.,0.));
            #31=CARTESIAN_POINT('',(6.,3.));
            #32=POLYLINE('',(#30,#31));
            #33=DEFINITIONAL_REPRESENTATION('',(#32),#120);
            #34=PCURVE('',#14,#33);
            #35=PCURVE('',#15,#33);
            """, 120);

        var parent = (BSplineSurface)reader.ReadSurface(14);
        var replica = (BSplineSurface)reader.ReadSurface(15);
        await Assert.That(ReferenceEquals(replica, reader.ReadSurface(15))).IsTrue();
        await Assert.That((replica.DegreeU, replica.DegreeV, replica.ControlPointCountU, replica.ControlPointCountV)).IsEqualTo((1, 1, 2, 2));
        await Assert.That(replica.KnotsU.SequenceEqual([-2d, 2, 6, 10])).IsTrue();
        await Assert.That(replica.KnotsV.SequenceEqual([-5d, -3, 3, 8])).IsTrue();
        await Assert.That(replica.Weights.SequenceEqual([1d, 1, 1, 2])).IsTrue();
        await Assert.That(replica.ActiveSurfaceBounds).IsEqualTo(new Bounds2d(2, -3, 6, 3));
        Point3d[] expectedControls = [Inches(5, -1, 2), Inches(3, -1, 2), Inches(5, 1, 2), Inches(3, 1, 4)];
        for (var i = 0; i < expectedControls.Length; i++)
            await Assert.That(replica.ControlPoints[i].OffsetFrom(expectedControls[i]).Length).IsLessThan(1e-11);

        var uv = new Point2d(4, 0);
        var parentCurve = reader.ReadParameterCurve(34);
        var replicaCurve = reader.ReadParameterCurve(35);
        await Assert.That(ReferenceEquals(replicaCurve.Surface, replica)).IsTrue();
        await Assert.That(parentCurve.Evaluate(0)).IsEqualTo(uv);
        await Assert.That(replicaCurve.Evaluate(0)).IsEqualTo(uv);
        await Assert.That(replicaCurve.Evaluate(1)).IsEqualTo(new Point2d(6, 3));

        // At the middle of the rational bilinear patch the weight is 5/4 and the point is (3/5, 3/5, 2/5) inches.
        var jet = replica.EvaluateWithDerivatives(uv.X, uv.Y);
        var expected = Inches(3.8, .2, 2.8);
        await Assert.That(parent.Evaluate(uv.X, uv.Y).OffsetFrom(Inches(.6, .6, .4)).Length).IsLessThan(1e-11);
        await Assert.That(jet.Point.OffsetFrom(expected).Length).IsLessThan(1e-11);
        await Assert.That(jet.DerivativeU.Subtract(new Vector3d(-.08, .48, .32).Scale(MillimetersPerInch)).Length).IsLessThan(1e-11);
        await Assert.That(jet.DerivativeV.Subtract(new Vector3d(-.32, .32 / 6, 1.28 / 6).Scale(MillimetersPerInch)).Length)
            .IsLessThan(1e-11);
        await Assert.That(replicaCurve.EvaluateOnSurface(0).OffsetFrom(expected).Length).IsLessThan(1e-11);
    }

    /// <summary>Retains the distinct limits and derivatives when the STEP spline has a full-multiplicity interior U knot.</summary>
    [Test]
    public async Task Should_transform_both_sides_of_an_authored_surface_break()
    {
        var reader = Read("""
            #21=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',#5,$,#20,2.,#2);
            #40=CARTESIAN_POINT('',(0.,0.,0.));
            #41=CARTESIAN_POINT('',(0.,1.,0.));
            #42=CARTESIAN_POINT('',(1.,0.,0.));
            #43=CARTESIAN_POINT('',(1.,1.,0.));
            #44=CARTESIAN_POINT('',(3.,0.,0.));
            #45=CARTESIAN_POINT('',(3.,1.,0.));
            #46=CARTESIAN_POINT('',(4.,0.,0.));
            #47=CARTESIAN_POINT('',(4.,1.,0.));
            #48=(BOUNDED_SURFACE() B_SPLINE_SURFACE(1,1,((#40,#41),(#42,#43),(#44,#45),(#46,#47)),.UNSPECIFIED.,.F.,.F.,.F.)
                B_SPLINE_SURFACE_WITH_KNOTS((2,2,2),(2,2),(2.,4.,6.),(-3.,3.),.UNSPECIFIED.) GEOMETRIC_REPRESENTATION_ITEM()
                RATIONAL_B_SPLINE_SURFACE(((1.,1.),(2.,2.),(1.,1.),(2.,2.))) REPRESENTATION_ITEM('') SURFACE());
            #49=SURFACE_REPLICA('',#48,#21);
            """);

        var parent = (HomogeneousBSplineSurface)reader.ReadSurface(48);
        var replica = (HomogeneousBSplineSurface)reader.ReadSurface(49);
        await Assert.That((replica.DegreeU, replica.DegreeV)).IsEqualTo((1, 1));
        await Assert.That(replica.KnotsU.SequenceEqual([2d, 2, 4, 4, 6, 6])).IsTrue();
        await Assert.That(replica.KnotsV.SequenceEqual([-3d, -3, 3, 3])).IsTrue();
        for (var i = 0; i < parent.ControlPoints.Length; i++)
            await Assert.That(replica.ControlPoints[i].Weight).IsEqualTo(parent.ControlPoints[i].Weight);

        var left = replica.EvaluateWithDerivatives(4, 0, SplineKnotSide.Left, SplineKnotSide.Right);
        var right = replica.EvaluateWithDerivatives(4, 0, SplineKnotSide.Right, SplineKnotSide.Right);
        await Assert.That(left.Point.OffsetFrom(new(4, 1, 2)).Length).IsLessThan(1e-12);
        await Assert.That(right.Point.OffsetFrom(new(4, 5, 2)).Length).IsLessThan(1e-12);
        await Assert.That(left.DerivativeU.Subtract(new(0, .5, 0)).Length).IsLessThan(1e-12);
        await Assert.That(right.DerivativeU.Subtract(new(0, 2, 0)).Length).IsLessThan(1e-12);
    }

    /// <summary>Preserves a smallest positive weight only when the replica retains its Cartesian corner.</summary>
    [Test]
    [Arguments("0.25", false)]
    [Arguments("2.", true)]
    public async Task Should_require_a_representable_image_of_a_subnormal_weighted_control(string scale, bool representable)
    {
        var reader = Read($"""
            #21=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',$,$,#22,{scale},$);
            #22=CARTESIAN_POINT('',(0.,0.,0.));
            #40=CARTESIAN_POINT('',(1.,2.,3.));
            #41=CARTESIAN_POINT('',(0.,1.,0.));
            #42=CARTESIAN_POINT('',(1.,0.,0.));
            #43=CARTESIAN_POINT('',(1.,1.,0.));
            #44=CARTESIAN_POINT('',(3.,0.,0.));
            #45=CARTESIAN_POINT('',(3.,1.,0.));
            #46=CARTESIAN_POINT('',(4.,0.,0.));
            #47=CARTESIAN_POINT('',(4.,1.,0.));
            #48=(BOUNDED_SURFACE() B_SPLINE_SURFACE(1,1,((#40,#41),(#42,#43),(#44,#45),(#46,#47)),.UNSPECIFIED.,.F.,.F.,.F.)
                B_SPLINE_SURFACE_WITH_KNOTS((2,2,2),(2,2),(2.,4.,6.),(-3.,3.),.UNSPECIFIED.) GEOMETRIC_REPRESENTATION_ITEM()
                RATIONAL_B_SPLINE_SURFACE(((4.9406564584124654E-324,1.),(1.,1.),(1.,1.),(1.,1.))) REPRESENTATION_ITEM('') SURFACE());
            #49=SURFACE_REPLICA('',#48,#21);
            """);

        var parent = (HomogeneousBSplineSurface)reader.ReadSurface(48);
        await Assert.That(parent.ControlPoints[0].Weight).IsEqualTo(double.Epsilon);
        await Assert.That(parent.Evaluate(2, -3)).IsEqualTo(new Point3d(1, 2, 3));
        if (!representable)
        {
            await Assert.That(() => reader.ReadSurface(49)).Throws<StepGeometryException>()
                .WithMessageMatching("*#49*loses precision in its Cartesian projection*");
            return;
        }

        var replica = (HomogeneousBSplineSurface)reader.ReadSurface(49);
        await Assert.That(replica.ControlPoints[0].Weight).IsEqualTo(double.Epsilon);
        await Assert.That(replica.Evaluate(2, -3)).IsEqualTo(new Point3d(2, 4, 6));
    }

    /// <summary>Refuses an improper transformation before moving the spline control net.</summary>
    [Test]
    public async Task Should_refuse_to_mirror_the_surface()
    {
        var reader = Read($"""
            {RationalPatch}
            #21=CARTESIAN_TRANSFORMATION_OPERATOR_3D('','',#3,#6,#20,2.,#2);
            """);

        await Assert.That(() => reader.ReadSurface(15)).Throws<NotSupportedException>().WithMessageMatching("*mirrors*");
    }

    /// <summary>Refuses a positive similarity if its stored image merges distinct spline controls.</summary>
    [Test]
    public async Task Should_refuse_to_collapse_distinct_surface_controls()
    {
        var reader = Read($"""
            {RationalPatch}
            #21=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',$,$,#20,1.E-20,$);
            """);

        await Assert.That(() => reader.ReadSurface(15)).Throws<StepGeometryException>().WithMessageMatching("*controls collapse*");
    }

    private static Point3d Inches(double x, double y, double z) =>
        new(x * MillimetersPerInch, y * MillimetersPerInch, z * MillimetersPerInch);

    private static StepGeometryReader Read(string data, ulong? contextId = null) => new(StepPart21.Parse($"""
        ISO-10303-21;
        HEADER;
        FILE_DESCRIPTION((''),'2;1');
        FILE_NAME('replica.stp','',(''),(''),'','','');
        FILE_SCHEMA(('AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF'));
        ENDSEC;
        DATA;
        {Base}
        {data}
        ENDSEC;
        END-ISO-10303-21;
        """), contextId);
}
