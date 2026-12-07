// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts swept profile replication in solidcore-step/src/read.rs, topology.rs and eval.rs.

using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepWrappedSweepReplicaTests
{
    private const string LineSweeps = """
        #200=LINE('',#14,#17);
        #201=TRIMMED_CURVE('',#200,(PARAMETER_VALUE(2.)),(PARAMETER_VALUE(0.5)),.F.,.PARAMETER.);
        #202=CARTESIAN_POINT('',(5.,0.,0.));
        #203=CARTESIAN_TRANSFORMATION_OPERATOR_3D('','',#5,$,#202,2.,#2);
        #204=CURVE_REPLICA('',#201,#203);
        #205=SURFACE_OF_LINEAR_EXTRUSION('',#204,#12);
        #206=CARTESIAN_POINT('',(-2.,1.,4.));
        #207=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',$,$,#206,2.,$);
        #208=SURFACE_REPLICA('',#205,#207);
        """;

    /// <summary>Moves the native circle phase through nested curve replicas and trims while preserving the raw directed sweep.</summary>
    [Test]
    public async Task Should_materialize_the_circle_phase_through_nested_sweep_profile_wrappers()
    {
        var reader = Read("""
            #200=CIRCLE('',#4,3.);
            #201=TRIMMED_CURVE('',#200,(PARAMETER_VALUE(1.5707963267948966)),(PARAMETER_VALUE(0.)),.F.,.PARAMETER.);
            #202=CARTESIAN_POINT('',(5.,0.,0.));
            #203=CARTESIAN_TRANSFORMATION_OPERATOR_3D('','',#5,$,#202,2.,#2);
            #204=CURVE_REPLICA('',#201,#203);
            #205=CARTESIAN_POINT('',(-1.,0.,0.));
            #206=CARTESIAN_POINT('',(5.,6.,0.));
            #207=TRIMMED_CURVE('',#204,(#205,PARAMETER_VALUE(0.125)),(#206,PARAMETER_VALUE(1.25)),.T.,.CARTESIAN.);
            #208=CARTESIAN_POINT('',(1.,2.,3.));
            #209=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',$,$,#208,0.5,$);
            #210=CURVE_REPLICA('',#207,#209);
            #211=SURFACE_OF_LINEAR_EXTRUSION('',#210,#12);
            #212=SURFACE_OF_REVOLUTION('',#210,#9);
            #213=CARTESIAN_POINT('',(-2.,1.,4.));
            #214=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',$,$,#213,2.,$);
            #215=SURFACE_REPLICA('',#211,#214);
            #216=SURFACE_REPLICA('',#212,#214);
            """);
        var raw = (LinearExtrusionSurface3d)reader.ReadSurface(211);
        var rawTrim = (StepTrimmedCurve)((StepCurveReplica)raw.Profile).Parent;
        await Assert.That(rawTrim.Preference).IsEqualTo(StepTrimPreference.Cartesian);
        await Assert.That(rawTrim.DomainStart).IsEqualTo(0d).Within(1e-14);
        await Assert.That(rawTrim.DomainEnd).IsEqualTo(Math.PI / 2).Within(1e-14);
        await Near(raw.EvaluateWithDerivatives(rawTrim.DomainStart, .5), new(.5, 2, 5), new(0, 3, 0), new(0, 0, 4));

        var extrusion = (LinearExtrusionSurface3d)reader.ReadSurface(215);
        var revolution = (PlacedRevolutionSurface3d)reader.ReadSurface(216);
        await Assert.That(((Circle3d)extrusion.Profile).Radius).IsEqualTo(6d);
        await Assert.That(((Circle3d)revolution.Profile).Radius).IsEqualTo(6d);
        await Assert.That(revolution.ProfilePeriod).IsEqualTo((double?)Math.Tau);
        await Assert.That(revolution.ProfileParameterFirst).IsFalse();
        await Assert.That(revolution.Placement).IsEqualTo(Transform3d.Identity);
        await Near(extrusion.EvaluateWithDerivatives(0, .5), new(5, 11, 14), new(-6, 0, 0), new(0, 0, 8));
        await Near(extrusion.Evaluate(Math.PI, .5), new(5, -1, 14));
        await Near(revolution.EvaluateWithDerivatives(Math.PI / 2, Math.Tau), new(-12, 8, 10), new(-7, -10, 0), new(0, -6, 0));
        await Near(raw.Evaluate(rawTrim.DomainStart, .5), new(.5, 2, 5));
    }

    /// <summary>Retains the original line parameter and speed after discarding its sweep replica's authored profile trim.</summary>
    [Test]
    public async Task Should_retain_straight_profile_parameter_speed_and_convert_only_world_lengths()
    {
        var reader = Read(LineSweeps + """
            #220=CARTESIAN_POINT('',(3.,0.25));
            #221=LINE('',#220,#82);
            #222=DEFINITIONAL_REPRESENTATION('',(#221),#84);
            #223=PCURVE('',#208,#222);
            """, 120);
        var raw = (LinearExtrusionSurface3d)reader.ReadSurface(205);
        await Near(raw.EvaluateWithDerivatives(.5, .5), Inches(5, 16, 2), VectorInches(0, -6, 0), VectorInches(0, 0, 4));
        await Assert.That(() => raw.Evaluate(3, .5)).Throws<ArgumentOutOfRangeException>();
        var extrusion = (LinearExtrusionSurface3d)reader.ReadSurface(208);
        await Assert.That(((Line3d)extrusion.Profile).Direction.Y).IsEqualTo(12 * 25.4).Within(1e-12);
        await Near(extrusion.EvaluateWithDerivatives(3, .5), Inches(8, 45, 8), VectorInches(0, 12, 0), VectorInches(0, 0, 8));
        var parameters = reader.ReadParameterCurve(223);
        await Assert.That(parameters.Evaluate(.25)).IsEqualTo(new Point2d(3, .5));
        await Near(parameters.EvaluateOnSurface(.25), Inches(8, 45, 8));
    }

    /// <summary>Reads wrapped circular sweep pcurves in degrees while preserving the replica's basis angular phase.</summary>
    [Test]
    public async Task Should_keep_circular_pcurve_units_when_the_replica_discards_a_reversed_trim()
    {
        var reader = Read("""
            #200=CIRCLE('',#4,3.);
            #201=TRIMMED_CURVE('',#200,(PARAMETER_VALUE(90.)),(PARAMETER_VALUE(0.)),.F.,.PARAMETER.);
            #202=SURFACE_OF_LINEAR_EXTRUSION('',#201,#12);
            #203=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',$,$,#1,2.,$);
            #204=SURFACE_REPLICA('',#202,#203);
            #205=PCURVE('',#204,#85);
            """, 120);
        var raw = (LinearExtrusionSurface3d)reader.ReadSurface(202);
        await Near(raw.Evaluate(raw.Profile.DomainEnd, .5), Inches(3, 0, 2));
        var parameters = reader.ReadParameterCurve(205);
        await Assert.That(parameters.Evaluate(.25).X).IsEqualTo(Math.PI / 2).Within(1e-14);
        await Assert.That(parameters.Evaluate(.25).Y).IsEqualTo(.5);
        await Near(parameters.EvaluateOnSurface(.25), Inches(0, 6, 4));
    }

    /// <summary>Refuses an improper inner map even when a second reflection would restore the final orientation.</summary>
    [Test]
    public async Task Should_refuse_double_reflection_within_the_swept_profile_replicas()
    {
        var reader = Read("""
            #200=CIRCLE('',#4,3.);
            #201=DIRECTION('',(0.,-1.,0.));
            #202=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',$,#3,#201,#1,1.,#2);
            #203=CURVE_REPLICA('',#200,#202);
            #204=CURVE_REPLICA('',#203,#202);
            #205=SURFACE_OF_LINEAR_EXTRUSION('',#204,#12);
            #206=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',$,$,#1,2.,$);
            #207=SURFACE_REPLICA('',#205,#206);
            """);
        await Near(reader.ReadSurface(205).Evaluate(Math.PI / 2, .5), new(0, 3, 2));
        await Assert.That(() => reader.ReadSurface(207)).Throws<NotSupportedException>()
            .WithMessageMatching("*#203*mirrors a wrapped sweep profile*");
    }

    /// <summary>Refuses an inner proper map when subnormal rounding materially changes its line velocity.</summary>
    [Test]
    public async Task Should_refuse_material_quantization_in_an_inner_curve_replica()
    {
        var reader = Read("""
            #200=LINE('',#1,#17);
            #201=DIRECTION('',(1.,1.,0.));
            #202=DIRECTION('',(-1.,1.,0.));
            #203=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',$,#201,#202,#1,4.9406564584124654E-324,#2);
            #204=CURVE_REPLICA('',#200,#203);
            #205=SURFACE_OF_LINEAR_EXTRUSION('',#204,#12);
            #206=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',$,$,#1,1.,$);
            #207=SURFACE_REPLICA('',#205,#206);
            """);
        await Assert.That(reader.ReadSurface(205).Evaluate(1, 0).X).IsEqualTo(3 * double.Epsilon);
        await Assert.That(() => reader.ReadSurface(207)).Throws<StepGeometryException>()
            .WithMessageMatching("*#204*local profile*precision*");
    }

    [Test]
    [Arguments(0, 3, 5)]
    [Arguments(1, 5, 2)]
    [Arguments(2, 2, 3)]
    public async Task Should_check_each_constant_ordinate_through_cancelling_curve_replica_translations(
        int coordinate, int normalId, int referenceId)
    {
        var lost = ReadOrbit("1.E-11");
        await Assert.That(Constant(lost.ReadSurface(228).Evaluate(0, 0))).IsEqualTo(0d);
        await Assert.That(() => lost.ReadSurface(230)).Throws<StepGeometryException>()
            .WithMessageMatching("*#224*local profile*precision*");

        var resolved = ReadOrbit("1.");
        await Assert.That(Constant(resolved.ReadSurface(228).Evaluate(0, 0))).IsEqualTo(1d);
        var moved = (LinearExtrusionSurface3d)resolved.ReadSurface(230);
        await Assert.That(Constant(moved.Evaluate(0, 0))).IsEqualTo(1e8);
        await Assert.That(((Circle3d)moved.Profile).Radius).IsEqualTo(.0001).Within(1e-19);

        StepGeometryReader ReadOrbit(string offset) => Read($"""
            #220=CARTESIAN_POINT('',({Address(offset)}));
            #221=AXIS2_PLACEMENT_3D('',#220,#{normalId},#{referenceId});
            #222=CIRCLE('',#221,1.E-12);
            #223=CARTESIAN_POINT('',({Address("1.E8")}));
            #232=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',$,$,#223,1.,$);
            #224=CURVE_REPLICA('',#222,#232);
            #225=CARTESIAN_POINT('',({Address("-1.E8")}));
            #226=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',$,$,#225,1.,$);
            #227=CURVE_REPLICA('',#224,#226);
            #231=VECTOR('',#{normalId},4.);
            #228=SURFACE_OF_LINEAR_EXTRUSION('',#227,#231);
            #229=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',$,$,#1,1.E8,$);
            #230=SURFACE_REPLICA('',#228,#229);
            """);

        string Address(string value) => coordinate switch { 0 => $"{value},0.,0.", 1 => $"0.,{value},0.", _ => $"0.,0.,{value}" };
        double Constant(Point3d point) => coordinate switch { 0 => point.X, 1 => point.Y, _ => point.Z };
    }

    private static async Task Near((Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) actual,
        Point3d point, Vector3d u, Vector3d v)
    {
        await Near(actual.Point, point);
        await Assert.That(actual.DerivativeU.Subtract(u).Length).IsLessThan(1e-12);
        await Assert.That(actual.DerivativeV.Subtract(v).Length).IsLessThan(1e-12);
    }

    private static async Task Near(Point3d actual, Point3d expected) =>
        await Assert.That(actual.OffsetFrom(expected).Length).IsLessThan(1e-12);

    private static Point3d Inches(double x, double y, double z) => new(25.4 * x, 25.4 * y, 25.4 * z);

    private static Vector3d VectorInches(double x, double y, double z) => new(25.4 * x, 25.4 * y, 25.4 * z);

    private static StepGeometryReader Read(string definitions, ulong? contextId = null)
    {
        var path = Path.Combine(AppContext.BaseDirectory, "Reference", "step_sweeps.stp");
        var fixture = File.ReadAllText(path);
        return new(StepPart21.Parse(fixture.Insert(fixture.LastIndexOf("ENDSEC;", StringComparison.Ordinal), definitions + "\n")), contextId);
    }
}
