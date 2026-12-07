// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the surface replica cases in solidcore-step/src/geom_tests.rs and the analytic charts in eval.rs.

using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepExpandedAnalyticSurfaceReplicaTests
{
    private const string Base = """
        #1=CARTESIAN_POINT('',(0.,0.,0.));
        #2=DIRECTION('',(0.,0.,1.));
        #3=DIRECTION('',(1.,0.,0.));
        #4=AXIS2_PLACEMENT_3D('',#1,#2,#3);
        #5=DIRECTION('',(0.,1.,0.));
        #6=DIRECTION('',(0.,-1.,0.));
        #8=CARTESIAN_POINT('',(1.,2.,3.));
        #9=AXIS2_PLACEMENT_3D('',#8,#2,#3);
        #20=CARTESIAN_POINT('',(5.,0.,0.));
        #100=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.));
        #101=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(25.4),#100);
        #102=(CONVERSION_BASED_UNIT('inch',#101)LENGTH_UNIT()NAMED_UNIT(*));
        #103=(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.RADIAN.));
        #104=PLANE_ANGLE_MEASURE_WITH_UNIT(PLANE_ANGLE_MEASURE(0.017453292519943295),#103);
        #105=(CONVERSION_BASED_UNIT('degree',#104)NAMED_UNIT(*)PLANE_ANGLE_UNIT());
        #120=(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNIT_ASSIGNED_CONTEXT((#102,#105))REPRESENTATION_CONTEXT('',''));
        """;

    /// <summary>Moves a rigid cone through each pinned operator layout and retains its angular and axial chart.</summary>
    [Test]
    [Arguments("('','','',#5,$,#20,1.,#2)")]
    [Arguments("('','',#5,$,#20,1.,#2)")]
    [Arguments("('',#5,$,#20,1.,#2)")]
    public async Task Should_retain_the_cones_length_axis_and_angular_parameter(string op)
    {
        var reader = Read($"""
            #10=CONICAL_SURFACE('',#4,4.,45.);
            #11=SURFACE_REPLICA('',#10,#21);
            #21=CARTESIAN_TRANSFORMATION_OPERATOR_3D{op};
            #31=CARTESIAN_POINT('',(90.,2.));
            #32=CARTESIAN_POINT('',(180.,3.));
            #33=POLYLINE('',(#31,#32));
            #34=DEFINITIONAL_REPRESENTATION('',(#33),#120);
            #35=PCURVE('',#11,#34);
            """, 120);

        var cone = (ConeSurface3d)reader.ReadSurface(11);
        var curve = reader.ReadParameterCurve(35);
        var uv = curve.Evaluate(0);
        var jet = cone.EvaluateWithDerivatives(uv.X, uv.Y);

        await Assert.That(ReferenceEquals(curve.Surface, cone)).IsTrue();
        await Assert.That(cone.RadiusAtOrigin).IsEqualTo(101.6).Within(1e-12);
        await Assert.That(cone.HalfAngleRadians).IsEqualTo(Math.PI / 4).Within(1e-12);
        await Assert.That(uv.X).IsEqualTo(Math.PI / 2).Within(1e-12);
        await Assert.That(uv.Y).IsEqualTo(50.8).Within(1e-12);
        await Assert.That(jet.Point.OffsetFrom(new(-25.4, 0, 50.8)).Length).IsLessThan(1e-11);
        await Assert.That(jet.DerivativeU.Subtract(new(0, -152.4, 0)).Length).IsLessThan(1e-11);
        await Assert.That(jet.DerivativeV.Subtract(new(-1, 0, 1)).Length).IsLessThan(1e-12);
        await Assert.That(curve.EvaluateOnSurface(0)).IsEqualTo(jet.Point);
    }

    /// <summary>Matches the pinned scaled sphere and checks that the original angular chart remains in radians.</summary>
    [Test]
    public async Task Should_scale_the_sphere_with_its_angles_unchanged()
    {
        var reader = Read("""
            #10=SPHERICAL_SURFACE('',#4,10.);
            #11=SURFACE_REPLICA('',#10,#21);
            #21=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',$,$,#20,2.,$);
            """);

        var sphere = (SphereSurface3d)reader.ReadSurface(11);
        var jet = sphere.EvaluateWithDerivatives(Math.PI / 2, Math.PI / 6);
        var equatorialRadius = 10 * Math.Sqrt(3);

        await Assert.That(sphere.Radius).IsEqualTo(20d);
        await Assert.That(sphere.Evaluate(0, 0)).IsEqualTo(new Point3d(25, 0, 0));
        await Assert.That(jet.Point.OffsetFrom(new(5, equatorialRadius, 10)).Length).IsLessThan(1e-12);
        await Assert.That(jet.DerivativeU.Subtract(new(-equatorialRadius, 0, 0)).Length).IsLessThan(1e-12);
        await Assert.That(jet.DerivativeV.Subtract(new(0, -10, equatorialRadius)).Length).IsLessThan(1e-12);
        await Assert.That(((SphereSurface3d)reader.ReadSurface(10)).Radius).IsEqualTo(10d);
    }

    /// <summary>Checks the placed torus and both inherited angular parameters through nested replicas and a trim.</summary>
    [Test]
    public async Task Should_keep_both_torus_angles_through_scaled_replicas_and_a_rectangular_trim()
    {
        var reader = Read("""
            #10=TOROIDAL_SURFACE('',#9,10.,2.);
            #11=SURFACE_REPLICA('',#10,#21);
            #12=SURFACE_REPLICA('',#11,#23);
            #21=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',#5,$,#20,2.,#2);
            #22=CARTESIAN_POINT('',(0.,0.,1.));
            #23=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',$,$,#22,0.25,$);
            #31=CARTESIAN_POINT('',(90.,90.));
            #32=CARTESIAN_POINT('',(180.,0.));
            #33=POLYLINE('',(#31,#32));
            #34=DEFINITIONAL_REPRESENTATION('',(#33),#120);
            #35=PCURVE('',#12,#34);
            #36=RECTANGULAR_TRIMMED_SURFACE('',#12,0.,180.,-45.,135.,.T.,.T.);
            #37=PCURVE('',#36,#34);
            """, 120);

        var first = (TorusSurface3d)reader.ReadSurface(11);
        var torus = (TorusSurface3d)reader.ReadSurface(12);
        var trimmed = (StepRectangularTrimmedSurface)reader.ReadSurface(36);
        var plainCurve = reader.ReadParameterCurve(35);
        var trimmedCurve = reader.ReadParameterCurve(37);
        var jet = torus.EvaluateWithDerivatives(Math.PI / 2, Math.PI / 2);
        var expected = new Point3d(-120.65, 12.7, 88.9);

        await Assert.That(first.MajorRadius).IsEqualTo(508d).Within(1e-12);
        await Assert.That(torus.Frame.Origin.OffsetFrom(new(6.35, 12.7, 63.5)).Length).IsLessThan(1e-11);
        await Assert.That(torus.MajorRadius).IsEqualTo(127d).Within(1e-12);
        await Assert.That(torus.MinorRadius).IsEqualTo(25.4).Within(1e-12);
        await Assert.That(jet.Point.OffsetFrom(expected).Length).IsLessThan(1e-11);
        await Assert.That(jet.DerivativeU.Subtract(new(0, -127, 0)).Length).IsLessThan(1e-11);
        await Assert.That(jet.DerivativeV.Subtract(new(25.4, 0, 0)).Length).IsLessThan(1e-11);
        await Assert.That(ReferenceEquals(trimmed.Basis, torus)).IsTrue();
        await Assert.That(ReferenceEquals(plainCurve.Surface, torus)).IsTrue();
        await Assert.That(ReferenceEquals(trimmedCurve.Surface, trimmed)).IsTrue();
        await Assert.That(trimmed.FirstCorner.Y).IsEqualTo(-Math.PI / 4).Within(1e-12);
        await Assert.That(trimmed.SecondCorner.X).IsEqualTo(Math.PI).Within(1e-12);
        await Assert.That(trimmed.SecondCorner.Y).IsEqualTo(3 * Math.PI / 4).Within(1e-12);
        foreach (var curve in new[] { plainCurve, trimmedCurve })
        {
            var uv = curve.Evaluate(0);
            await Assert.That(uv.X).IsEqualTo(Math.PI / 2).Within(1e-12);
            await Assert.That(uv.Y).IsEqualTo(Math.PI / 2).Within(1e-12);
            await Assert.That(curve.EvaluateOnSurface(0).OffsetFrom(expected).Length).IsLessThan(1e-11);
        }
    }

    /// <summary>Preserves unit scale for cones and rejects reflected operators.</summary>
    [Test]
    [Arguments("CONICAL_SURFACE('',#4,4.,0.5)", "('',$,$,#20,1.0000000000000002,$)", "scales its parent cone")]
    [Arguments("CONICAL_SURFACE('',#4,4.,0.5)", "('','',#3,#6,#20,1.,#2)", "mirrors")]
    [Arguments("SPHERICAL_SURFACE('',#4,10.)", "('','',#3,#6,#20,2.,#2)", "mirrors")]
    [Arguments("TOROIDAL_SURFACE('',#4,10.,2.)", "('','',#3,#6,#20,2.,#2)", "mirrors")]
    public async Task Should_refuse_a_placement_outside_the_supported_contract(string parent, string op, string reason)
    {
        var reader = Read($"""
            #10={parent};
            #11=SURFACE_REPLICA('',#10,#21);
            #21=CARTESIAN_TRANSFORMATION_OPERATOR_3D{op};
            """);

        await Assert.That(() => reader.ReadSurface(11)).Throws<NotSupportedException>().WithMessageMatching($"*{reason}*");
    }

    /// <summary>Refuses a positive scale when a radius rounds to zero or the torus radii become equal.</summary>
    [Test]
    [Arguments("SPHERICAL_SURFACE('',#4,0.1)", "finite and positive")]
    [Arguments("TOROIDAL_SURFACE('',#4,1.25,1.)", "distinct ring torus radii")]
    public async Task Should_refuse_unrepresentable_scaled_radii(string parent, string reason)
    {
        var reader = Read($"""
            #10={parent};
            #11=SURFACE_REPLICA('',#10,#21);
            #21=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',$,$,#1,4.9406564584124654E-324,$);
            """);

        await Assert.That(() => reader.ReadSurface(11)).Throws<StepGeometryException>().WithMessageMatching($"*{reason}*");
    }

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
