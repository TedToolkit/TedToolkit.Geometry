// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the ellipse case of solidcore-step/src/topology.rs::replicate and its use by read.rs::replicate_surface.

using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepWrappedEllipseSweepReplicaTests
{
    /// <summary>Preserves original ellipse phase, full angle domain, and sweep derivatives through nested proper curve replicas.</summary>
    [Test]
    public async Task Should_move_a_wrapped_ellipse_in_both_sweeps_without_rephasing_it()
    {
        var reader = Read("""
            #200=ELLIPSE('',#4,4.,2.);
            #201=TRIMMED_CURVE('',#200,(PARAMETER_VALUE(1.5707963267948966)),(PARAMETER_VALUE(0.)),.F.,.PARAMETER.);
            #202=CARTESIAN_POINT('',(5.,0.,0.));
            #203=CARTESIAN_TRANSFORMATION_OPERATOR_3D('','',#5,$,#202,2.,#2);
            #204=CURVE_REPLICA('',#201,#203);
            #205=CARTESIAN_POINT('',(1.,2.,3.));
            #206=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',$,$,#205,0.5,$);
            #207=CURVE_REPLICA('',#204,#206);
            #208=SURFACE_OF_LINEAR_EXTRUSION('',#207,#12);
            #209=SURFACE_OF_REVOLUTION('',#207,#9);
            #210=CARTESIAN_POINT('',(-2.,1.,4.));
            #211=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',$,$,#210,2.,$);
            #212=SURFACE_REPLICA('',#208,#211);
            #213=SURFACE_REPLICA('',#209,#211);
            """);
        var raw = (LinearExtrusionSurface3d)reader.ReadSurface(208);
        await Assert.That((raw.Profile.DomainStart, raw.Profile.DomainEnd)).IsEqualTo((0d, Math.PI / 2));
        await Near(raw.EvaluateWithDerivatives(0, .5), new(1.5, 2, 5), new(0, 4, 0), new(0, 0, 4));
        await Assert.That(() => raw.Evaluate(Math.PI, .5)).Throws<ArgumentOutOfRangeException>();

        var extrusion = (LinearExtrusionSurface3d)reader.ReadSurface(212);
        var revolution = (PlacedRevolutionSurface3d)reader.ReadSurface(213);
        var ellipse = (Ellipse3d)extrusion.Profile;
        await Assert.That((ellipse.XRadius, ellipse.YRadius)).IsEqualTo((8d, 4d));
        await Assert.That((extrusion.Profile.DomainStart, extrusion.Profile.DomainEnd)).IsEqualTo((0d, Math.Tau));
        await Assert.That((Ellipse3d)revolution.Profile).IsEqualTo(ellipse);
        await Assert.That(revolution.ProfilePeriod).IsEqualTo((double?)Math.Tau);
        await Assert.That(revolution.ProfileParameterFirst).IsFalse();
        await Near(extrusion.EvaluateWithDerivatives(0, .5), new(5, 13, 14), new(-4, 0, 0), new(0, 0, 8));
        await Near(extrusion.Evaluate(Math.PI, .5), new(5, -3, 14));
        await Near(revolution.EvaluateWithDerivatives(Math.PI / 2, Math.Tau),
            new(-14, 8, 10), new(-7, -12, 0), new(0, -4, 0));
        await Near(raw.Evaluate(0, .5), new(1.5, 2, 5));
    }

    /// <summary>Checks each inner ellipse coordinate against its own active semiaxis at the available placement precision.</summary>
    [Test]
    public async Task Should_decline_a_minor_axis_translation_that_loses_the_wrapped_ellipse_profile()
    {
        var reader = Read("""
            #200=ELLIPSE('',#4,536870912.,0.00390625);
            #201=CARTESIAN_POINT('',(0.,1048576.,0.));
            #202=CARTESIAN_POINT('',(1048576.,0.,0.));
            #203=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',$,$,#201,5.9604644775390625E-8,$);
            #204=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',$,$,#202,5.9604644775390625E-8,$);
            #205=CURVE_REPLICA('',#200,#203);
            #206=CURVE_REPLICA('',#200,#204);
            #207=SURFACE_OF_REVOLUTION('',#205,#9);
            #208=SURFACE_OF_REVOLUTION('',#206,#9);
            #209=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',$,$,#1,1.,$);
            #210=SURFACE_REPLICA('',#207,#209);
            #211=SURFACE_REPLICA('',#208,#209);
            """);
        await Assert.That(() => reader.ReadSurface(210)).Throws<StepGeometryException>()
            .WithMessageMatching("*#205*local profile*precision*");
        var revolution = (PlacedRevolutionSurface3d)reader.ReadSurface(211);
        var ellipse = (Ellipse3d)revolution.Profile;
        await Assert.That(ellipse.XRadius).IsEqualTo(32d);
        await Assert.That(ellipse.YRadius).IsEqualTo(Math.ScaleB(1, -32));
        await Near(revolution.Evaluate(Math.PI / 2, 0), new(0, 1048608, 0), 1e-9);
    }

    /// <summary>Refuses loss of the constant ordinate of a thin ellipse while retaining an exactly representable ordinate.</summary>
    [Test]
    public async Task Should_use_the_shorter_semiaxis_to_check_the_wrapped_ellipses_constant_ordinate()
    {
        var lost = ReadOffset("1.E-9");
        await Assert.That(lost.ReadSurface(209).Evaluate(0, 0).Z).IsEqualTo(0d);
        await Assert.That(() => lost.ReadSurface(211)).Throws<StepGeometryException>()
            .WithMessageMatching("*#205*local profile*precision*");

        var resolved = ReadOffset("1.");
        await Assert.That(resolved.ReadSurface(209).Evaluate(0, 0).Z).IsEqualTo(1d);
        var moved = (LinearExtrusionSurface3d)resolved.ReadSurface(211);
        var ellipse = (Ellipse3d)moved.Profile;
        await Assert.That((ellipse.XRadius, ellipse.YRadius)).IsEqualTo((32e8, Math.ScaleB(1, -32) * 1e8));
        await Assert.That(moved.Evaluate(Math.PI / 2, 0).Z).IsEqualTo(1e8);

        static StepGeometryReader ReadOffset(string offset) => Read($"""
            #200=CARTESIAN_POINT('',(0.,0.,{offset}));
            #201=AXIS2_PLACEMENT_3D('',#200,#2,#3);
            #202=ELLIPSE('',#201,32.,2.3283064365386963E-10);
            #203=CARTESIAN_POINT('',(0.,0.,1.E8));
            #204=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',$,$,#203,1.,$);
            #205=CURVE_REPLICA('',#202,#204);
            #206=CARTESIAN_POINT('',(0.,0.,-1.E8));
            #207=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',$,$,#206,1.,$);
            #208=CURVE_REPLICA('',#205,#207);
            #209=SURFACE_OF_LINEAR_EXTRUSION('',#208,#12);
            #210=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',$,$,#1,1.E8,$);
            #211=SURFACE_REPLICA('',#209,#210);
            """);
    }

    /// <summary>Accepts exactly representable subnormal semiaxes and refuses quantization of rotated components or a scalar semiaxis.</summary>
    [Test]
    public async Task Should_preserve_only_resolved_wrapped_ellipse_semiaxes_at_subnormal_scale()
    {
        var reader = Read("""
            #200=ELLIPSE('',#4,2.,1.);
            #201=ELLIPSE('',#4,2.,1.25);
            #202=DIRECTION('',(1.,1.,0.));
            #203=DIRECTION('',(-1.,1.,0.));
            #204=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',$,$,#1,4.9406564584124654E-324,$);
            #205=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',$,#202,#203,#1,4.9406564584124654E-324,#2);
            #206=CURVE_REPLICA('',#200,#204);
            #207=CURVE_REPLICA('',#200,#205);
            #208=CURVE_REPLICA('',#201,#204);
            #209=SURFACE_OF_LINEAR_EXTRUSION('',#206,#12);
            #210=SURFACE_OF_LINEAR_EXTRUSION('',#207,#12);
            #211=SURFACE_OF_LINEAR_EXTRUSION('',#208,#12);
            #212=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',$,$,#1,1.,$);
            #213=SURFACE_REPLICA('',#209,#212);
            #214=SURFACE_REPLICA('',#210,#212);
            #215=SURFACE_REPLICA('',#211,#212);
            """);
        var extrusion = (LinearExtrusionSurface3d)reader.ReadSurface(213);
        var ellipse = (Ellipse3d)extrusion.Profile;
        await Assert.That((ellipse.XRadius, ellipse.YRadius)).IsEqualTo((2 * double.Epsilon, double.Epsilon));
        await Assert.That(extrusion.Evaluate(0, .25)).IsEqualTo(new Point3d(2 * double.Epsilon, 0, 1));
        await Assert.That(() => reader.ReadSurface(214)).Throws<StepGeometryException>()
            .WithMessageMatching("*#207*local profile*precision*");
        await Assert.That(() => reader.ReadSurface(215)).Throws<StepGeometryException>()
            .WithMessageMatching("*#208*ellipse semiaxis*");
    }

    private static async Task Near((Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) actual,
        Point3d point, Vector3d u, Vector3d v)
    {
        await Near(actual.Point, point);
        await Assert.That(actual.DerivativeU.Subtract(u).Length).IsLessThan(1e-12);
        await Assert.That(actual.DerivativeV.Subtract(v).Length).IsLessThan(1e-12);
    }

    private static async Task Near(Point3d actual, Point3d expected, double tolerance = 1e-12) =>
        await Assert.That(actual.OffsetFrom(expected).Length).IsLessThan(tolerance);

    private static StepGeometryReader Read(string definitions)
    {
        var path = Path.Combine(AppContext.BaseDirectory, "Reference", "step_sweeps.stp");
        var fixture = File.ReadAllText(path);
        return new(StepPart21.Parse(fixture.Insert(fixture.LastIndexOf("ENDSEC;", StringComparison.Ordinal), definitions + "\n")));
    }
}
