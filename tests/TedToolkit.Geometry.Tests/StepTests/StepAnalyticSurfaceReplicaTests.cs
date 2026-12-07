// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the analytic surface replica cases in solidcore-step/src/geom_tests.rs and topology_tests.rs.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepAnalyticSurfaceReplicaTests
{
    private const string Base = """
        #1=CARTESIAN_POINT('',(0.,0.,0.));
        #2=DIRECTION('',(0.,0.,1.));
        #3=DIRECTION('',(1.,0.,0.));
        #4=AXIS2_PLACEMENT_3D('',#1,#2,#3);
        #5=DIRECTION('',(0.,1.,0.));
        #6=DIRECTION('',(0.,-1.,0.));
        #7=DIRECTION('',(0.,0.,-1.));
        #20=CARTESIAN_POINT('',(5.,0.,0.));
        """;

    /// <summary>Moves the plane and cylinder through all pinned operator label layouts and keeps their source charts.</summary>
    [Test]
    [Arguments("('','','',#5,$,#20,1.,#2)")]
    [Arguments("('','',#5,$,#20,1.,#2)")]
    [Arguments("('',#5,$,#20,1.,#2)")]
    public async Task Should_move_the_surface_and_preserve_its_chart(string op)
    {
        var reader = Read($"""
            #10=PLANE('',#4);
            #11=SURFACE_REPLICA('',#10,#21);
            #12=CYLINDRICAL_SURFACE('',#4,10.);
            #13=SURFACE_REPLICA('',#12,#21);
            #21=CARTESIAN_TRANSFORMATION_OPERATOR_3D{op};
            """);

        var plane = (PlanarSurface3d)reader.ReadSurface(11);
        var cylinder = (CylinderSurface3d)reader.ReadSurface(13);
        var planeStation = plane.EvaluateWithDerivatives(1, 2);
        var cylinderStation = cylinder.EvaluateWithDerivatives(0, 3);
        await Assert.That(planeStation.Point).IsEqualTo(new Point3d(3, 1, 0));
        await Assert.That(planeStation.DerivativeU).IsEqualTo(new Vector3d(0, 1, 0));
        await Assert.That(planeStation.DerivativeV).IsEqualTo(new Vector3d(-1, 0, 0));
        await Assert.That(cylinder.Radius).IsEqualTo(10d);
        await Assert.That(cylinderStation.Point).IsEqualTo(new Point3d(5, 10, 3));
        await Assert.That(cylinderStation.DerivativeU).IsEqualTo(new Vector3d(-10, 0, 0));
        await Assert.That(cylinderStation.DerivativeV).IsEqualTo(new Vector3d(0, 0, 1));
        await Assert.That(cylinder.Evaluate(Math.PI / 2, 3).OffsetFrom(new(-5, 0, 3)).Length).IsLessThan(1e-12);
        await Assert.That(ReferenceEquals(cylinder, reader.ReadSurface(13))).IsTrue();
        await Assert.That(reader.ReadSurface(10).Evaluate(1, 2)).IsEqualTo(new Point3d(1, 2, 0));
    }

    /// <summary>Refuses a uniform scale that changes the length chart and any reflection of the surface.</summary>
    [Test]
    [Arguments("PLANE('',#4)", "('',$,$,#20,2.,$)", "scales")]
    [Arguments("CYLINDRICAL_SURFACE('',#4,10.)", "('',$,$,#20,2.,$)", "scales")]
    [Arguments("PLANE('',#4)", "('','',#3,#6,#20,1.,#2)", "mirrors")]
    [Arguments("CYLINDRICAL_SURFACE('',#4,10.)", "('','',#3,#6,#20,1.,#2)", "mirrors")]
    [Arguments("PLANE('',#4)", "('',$,$,#20,1.,#7)", "mirrors")]
    public async Task Should_refuse_a_surface_replica_with_an_incompatible_operator(string parent, string op, string reason)
    {
        var reader = Read($"""
            #10={parent};
            #11=SURFACE_REPLICA('',#10,#21);
            #21=CARTESIAN_TRANSFORMATION_OPERATOR_3D{op};
            """);

        await Assert.That(() => reader.ReadSurface(11)).Throws<NotSupportedException>().WithMessageMatching($"*{reason}*");
    }

    /// <summary>Reads the same dimensional UV parameters through nested rigid replicas and a rectangular trim.</summary>
    [Test]
    public async Task Should_inherit_angle_and_length_units_through_replica_and_trim_layers()
    {
        var reader = Read("""
            #10=CYLINDRICAL_SURFACE('',#4,10.);
            #11=SURFACE_REPLICA('',#10,#21);
            #12=SURFACE_REPLICA('',#11,#23);
            #21=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',#5,$,#20,1.,#2);
            #22=CARTESIAN_POINT('',(0.,0.,1.));
            #23=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',$,$,#22,$,$);
            #31=CARTESIAN_POINT('',(90.,2.));
            #32=CARTESIAN_POINT('',(180.,3.));
            #33=POLYLINE('',(#31,#32));
            #34=DEFINITIONAL_REPRESENTATION('',(#33),#120);
            #35=PCURVE('',#12,#34);
            #36=RECTANGULAR_TRIMMED_SURFACE('',#12,0.,180.,1.,4.,.T.,.T.);
            #37=PCURVE('',#36,#34);
            #100=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.));
            #101=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(25.4),#100);
            #102=(CONVERSION_BASED_UNIT('inch',#101)LENGTH_UNIT()NAMED_UNIT(*));
            #103=(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.RADIAN.));
            #104=PLANE_ANGLE_MEASURE_WITH_UNIT(PLANE_ANGLE_MEASURE(0.017453292519943295),#103);
            #105=(CONVERSION_BASED_UNIT('degree',#104)NAMED_UNIT(*)PLANE_ANGLE_UNIT());
            #120=(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNIT_ASSIGNED_CONTEXT((#102,#105))REPRESENTATION_CONTEXT('',''));
            """, 120);

        var cylinder = (CylinderSurface3d)reader.ReadSurface(12);
        var trimmed = (StepRectangularTrimmedSurface)reader.ReadSurface(36);
        var plainCurve = reader.ReadParameterCurve(35);
        var trimmedCurve = reader.ReadParameterCurve(37);
        await Assert.That(ReferenceEquals(trimmed.Basis, cylinder)).IsTrue();
        await Assert.That(ReferenceEquals(plainCurve.Surface, cylinder)).IsTrue();
        await Assert.That(ReferenceEquals(trimmedCurve.Surface, trimmed)).IsTrue();
        await Assert.That(cylinder.Radius).IsEqualTo(254d).Within(1e-12);
        await Assert.That(trimmed.FirstCorner.X).IsEqualTo(0d);
        await Assert.That(trimmed.SecondCorner.X).IsEqualTo(Math.PI).Within(1e-12);
        await Assert.That(trimmed.FirstCorner.Y).IsEqualTo(25.4).Within(1e-12);
        await Assert.That(trimmed.SecondCorner.Y).IsEqualTo(101.6).Within(1e-12);
        foreach (var curve in new[] { plainCurve, trimmedCurve })
        {
            var uv = curve.Evaluate(0);
            await Assert.That(uv.X).IsEqualTo(Math.PI / 2).Within(1e-12);
            await Assert.That(uv.Y).IsEqualTo(50.8).Within(1e-12);
            await Assert.That(curve.EvaluateOnSurface(0).OffsetFrom(new(-127, 0, 76.2)).Length).IsLessThan(1e-10);
        }
    }

    /// <summary>Retains the support and area of a planar face that refers to a moved plane.</summary>
    [Test]
    public async Task Should_read_a_planar_face_on_its_replica_support()
    {
        var reader = Read("""
            #10=PLANE('',#4);
            #11=SURFACE_REPLICA('',#10,#21);
            #21=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',#5,$,#20,1.,#2);
            #30=CARTESIAN_POINT('',(5.,0.,0.));
            #31=CARTESIAN_POINT('',(5.,2.,0.));
            #32=CARTESIAN_POINT('',(2.,0.,0.));
            #33=POLY_LOOP('',(#30,#31,#32));
            #34=FACE_OUTER_BOUND('',#33,.T.);
            #35=FACE_SURFACE('',(#34),#11,.T.);
            """);

        var record = reader.ReadPlanarFace(35);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((1, 3, 3));
        await Assert.That(body.GetFace(new(0)).Plane!.Evaluate(1, 2)).IsEqualTo(new Point3d(3, 1, 0));
        await Assert.That(body.GetSurfaceArea()).IsEqualTo(3d).Within(1e-9);
    }

    /// <summary>Refuses invalid transformation axes and boundedly terminates cyclic replica definitions.</summary>
    [Test]
    public async Task Should_refuse_invalid_replica_axes_and_cycles()
    {
        var reader = Read("""
            #10=PLANE('',#4);
            #11=SURFACE_REPLICA('',#12,#21);
            #12=SURFACE_REPLICA('',#11,#21);
            #13=SURFACE_REPLICA('',#10,#22);
            #21=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',$,$,#20,1.,$);
            #22=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',#2,$,#20,1.,#2);
            """);

        await Assert.That(() => reader.ReadSurface(11)).Throws<StepGeometryException>();
        await Assert.That(() => reader.ReadSurface(13)).Throws<StepGeometryException>();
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
