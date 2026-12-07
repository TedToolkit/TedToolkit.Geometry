// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-step/src/geom_tests.rs::surface_replica_of_a_swept_surface_moves_its_profile.

using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepSweptSurfaceReplicaTests
{
    private const double MillimetersPerInch = 25.4;

    /// <summary>Moves the exact profiles and both swept surfaces without changing their parameters.</summary>
    [Test]
    [Arguments(1d)]
    [Arguments(2d)]
    public async Task Should_move_circular_sweeps_in_their_original_charts(double scale)
    {
        var reader = Read(TurnedReplicas(scale));
        var revolution = (PlacedRevolutionSurface3d)reader.ReadSurface(202);
        var extrusion = (LinearExtrusionSurface3d)reader.ReadSurface(203);

        await Assert.That(((Circle3d)revolution.Profile).Radius).IsEqualTo(2 * scale);
        await Assert.That(((Circle3d)extrusion.Profile).Radius).IsEqualTo(3 * scale);
        await Assert.That(revolution.ProfileDomain).IsEqualTo(new ParameterInterval(0, Math.Tau));
        await Assert.That(revolution.ProfileParameterFirst).IsFalse();
        await Assert.That(revolution.Placement).IsEqualTo(Transform3d.Identity);
        await Assert.That(revolution.AxisOrigin).IsEqualTo(new Point3d(5, 0, 0));
        await Assert.That(revolution.AxisDirection).IsEqualTo(new Vector3d(0, 0, 1));
        await Assert.That(extrusion.TranslationPerUnit).IsEqualTo(new Vector3d(0, 0, 4 * scale));

        var revolved = revolution.EvaluateWithDerivatives(0, 0);
        await Assert.That(revolved.Point.OffsetFrom(new(5, 12 * scale, 0)).Length).IsLessThan(1e-12);
        await Assert.That(revolved.DerivativeU.Subtract(new(-12 * scale, 0, 0)).Length).IsLessThan(1e-12);
        await Assert.That(revolved.DerivativeV.Subtract(new(0, 0, -2 * scale)).Length).IsLessThan(1e-12);
        await Assert.That(revolution.Evaluate(Math.PI / 2, 0).OffsetFrom(new(5 - 12 * scale, 0, 0)).Length).IsLessThan(1e-12);

        var extruded = extrusion.EvaluateWithDerivatives(Math.PI / 2, .5);
        await Assert.That(extruded.Point.OffsetFrom(new(5 - 3 * scale, 0, 2 * scale)).Length).IsLessThan(1e-12);
        await Assert.That(extruded.DerivativeU.Subtract(new(0, -3 * scale, 0)).Length).IsLessThan(1e-12);
        await Assert.That(extruded.DerivativeV.Subtract(new(0, 0, 4 * scale)).Length).IsLessThan(1e-12);
    }

    /// <summary>Rotates the revolution axis and extrusion vector when the operator tilts the original axis.</summary>
    [Test]
    public async Task Should_turn_both_sweep_directions()
    {
        var reader = Read("""
            #200=CARTESIAN_POINT('',(5.,1.,-2.));
            #201=CARTESIAN_TRANSFORMATION_OPERATOR_3D('','',#3,#2,#200,2.,#204);
            #202=SURFACE_REPLICA('',#10,#201);
            #203=SURFACE_REPLICA('',#13,#201);
            #204=DIRECTION('',(0.,-1.,0.));
            """);
        var revolution = (PlacedRevolutionSurface3d)reader.ReadSurface(202);
        var extrusion = (LinearExtrusionSurface3d)reader.ReadSurface(203);

        await Assert.That(revolution.AxisOrigin).IsEqualTo(new Point3d(5, 1, -2));
        await Assert.That(revolution.AxisDirection).IsEqualTo(new Vector3d(0, -1, 0));
        await Assert.That(revolution.Evaluate(Math.PI / 2, 0).OffsetFrom(new(5, 1, 22)).Length).IsLessThan(1e-12);
        await Assert.That(extrusion.TranslationPerUnit).IsEqualTo(new Vector3d(0, -8, 0));
        await Assert.That(extrusion.Evaluate(0, .5).OffsetFrom(new(11, -3, -2)).Length).IsLessThan(1e-12);
    }

    /// <summary>Keeps both revolution angles and the dimensionless extrusion station in an inch and degree context.</summary>
    [Test]
    public async Task Should_lift_pcurves_using_the_parent_sweep_units()
    {
        var reader = Read(TurnedReplicas(2) + """
            #204=PCURVE('',#202,#85);
            #205=PCURVE('',#203,#85);
            #206=RECTANGULAR_TRIMMED_SURFACE('',#202,0.,180.,0.,45.,.T.,.T.);
            #207=RECTANGULAR_TRIMMED_SURFACE('',#203,0.,180.,0.,0.75,.T.,.T.);
            """, 120);

        var revolved = reader.ReadParameterCurve(204);
        var extruded = reader.ReadParameterCurve(205);
        var angle = .5 * Math.PI / 180;
        var revolutionUv = revolved.Evaluate(.25);
        var extrusionUv = extruded.Evaluate(.25);
        await Assert.That(ReferenceEquals(revolved.Surface, reader.ReadSurface(202))).IsTrue();
        await Assert.That(ReferenceEquals(extruded.Surface, reader.ReadSurface(203))).IsTrue();
        await Assert.That(revolutionUv.X).IsEqualTo(Math.PI / 2).Within(1e-14);
        await Assert.That(revolutionUv.Y).IsEqualTo(angle).Within(1e-14);
        await Assert.That(extrusionUv.X).IsEqualTo(Math.PI / 2).Within(1e-14);
        await Assert.That(extrusionUv.Y).IsEqualTo(.5).Within(1e-14);

        var expectedRevolution = Inches(5 - 2 * (10 + 2 * Math.Cos(angle)), 0, -4 * Math.Sin(angle));
        await Assert.That(revolved.EvaluateOnSurface(.25).OffsetFrom(expectedRevolution).Length).IsLessThan(1e-10);
        await Assert.That(extruded.EvaluateOnSurface(.25).OffsetFrom(Inches(-1, 0, 4)).Length).IsLessThan(1e-10);
        var revolutionTrim = (StepRectangularTrimmedSurface)reader.ReadSurface(206);
        var extrusionTrim = (StepRectangularTrimmedSurface)reader.ReadSurface(207);
        await Assert.That(ReferenceEquals(revolutionTrim.Basis, revolved.Surface)).IsTrue();
        await Assert.That(ReferenceEquals(extrusionTrim.Basis, extruded.Surface)).IsTrue();
        await Assert.That(revolutionTrim.SecondCorner.X).IsEqualTo(Math.PI).Within(1e-14);
        await Assert.That(revolutionTrim.SecondCorner.Y).IsEqualTo(Math.PI / 4).Within(1e-14);
        await Assert.That(extrusionTrim.SecondCorner.X).IsEqualTo(Math.PI).Within(1e-14);
        await Assert.That(extrusionTrim.SecondCorner.Y).IsEqualTo(.75).Within(1e-14);
    }

    /// <summary>Refuses an improper similarity for either kind of circular sweep.</summary>
    [Test]
    [Arguments(10)]
    [Arguments(13)]
    public async Task Should_refuse_a_mirrored_circular_sweep(int parent)
    {
        var reader = Read($"""
            #200=DIRECTION('',(0.,-1.,0.));
            #201=CARTESIAN_TRANSFORMATION_OPERATOR_3D('','',#3,#200,#1,2.,#2);
            #202=SURFACE_REPLICA('',#{parent},#201);
            """);
        await Assert.That(() => reader.ReadSurface(202)).Throws<NotSupportedException>().WithMessageMatching("*#202*mirrors*");
    }

    /// <summary>Preserves the speed and unbounded natural parameter of a swept STEP line.</summary>
    [Test]
    public async Task Should_move_line_profiles_without_rescaling_the_chart()
    {
        var reader = Read(TurnedReplicas(2) + """
            #210=SURFACE_REPLICA('',#18,#201);
            #211=SURFACE_REPLICA('',#19,#201);
            """);
        var revolution = (PlacedRevolutionSurface3d)reader.ReadSurface(210);
        var extrusion = (LinearExtrusionSurface3d)reader.ReadSurface(211);
        await Assert.That(((Line3d)revolution.Profile).Direction).IsEqualTo(new Vector3d(0, 0, 4));
        await Assert.That(((Line3d)extrusion.Profile).Direction).IsEqualTo(new Vector3d(0, 0, 4));
        await Assert.That(double.IsNegativeInfinity(revolution.Profile.DomainStart)).IsTrue();
        await Assert.That(double.IsPositiveInfinity(extrusion.Profile.DomainEnd)).IsTrue();
        var r = revolution.EvaluateWithDerivatives(Math.PI / 2, .25);
        await Assert.That(r.Point.OffsetFrom(new(1, 0, 1)).Length).IsLessThan(1e-12);
        await Assert.That(r.DerivativeU.Subtract(new(0, -4, 0)).Length).IsLessThan(1e-12);
        await Assert.That(r.DerivativeV.Subtract(new(0, 0, 4)).Length).IsLessThan(1e-12);
        var e = extrusion.EvaluateWithDerivatives(.25, .5);
        await Assert.That(e.Point).IsEqualTo(new Point3d(5, 7, 1));
        await Assert.That(e.DerivativeU).IsEqualTo(new Vector3d(0, 0, 4));
        await Assert.That(e.DerivativeV).IsEqualTo(new Vector3d(0, 6, 0));
    }

    /// <summary>Retains the direct spline degree, complete knots, weights and profile chart for both sweep kinds.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_move_spline_profiles_without_rebuilding_their_basis(bool rational)
    {
        var profile = rational ? """
            #210=(B_SPLINE_CURVE(2,(#1,#60,#62),.UNSPECIFIED.,.F.,.F.)
            B_SPLINE_CURVE_WITH_KNOTS((3,3),(0.,1.),.UNSPECIFIED.) RATIONAL_B_SPLINE_CURVE((1.,2.,1.)));
            """ : "#210=B_SPLINE_CURVE_WITH_KNOTS('',2,(#1,#60,#62),.UNSPECIFIED.,.F.,.F.,(3,3),(0.,1.),.UNSPECIFIED.);";
        var reader = Read(TurnedReplicas(2) + profile + """
            #211=SURFACE_OF_REVOLUTION('',#210,#9);
            #212=SURFACE_OF_LINEAR_EXTRUSION('',#210,#17);
            #213=SURFACE_REPLICA('',#211,#201);
            #214=SURFACE_REPLICA('',#212,#201);
            """);
        var original = (BSplineCurve)reader.ReadCurve(210);
        var revolution = (PlacedRevolutionSurface3d)reader.ReadSurface(213);
        var extrusion = (LinearExtrusionSurface3d)reader.ReadSurface(214);
        foreach (var curve in new[] { (BSplineCurve)revolution.Profile, (BSplineCurve)extrusion.Profile })
        {
            await Assert.That(curve.Degree).IsEqualTo(2);
            await Assert.That(curve.Knots.ToArray().SequenceEqual(original.Knots.ToArray())).IsTrue();
            await Assert.That(curve.Weights.ToArray().SequenceEqual(original.Weights.ToArray())).IsTrue();
        }
        var transform = reader.ReadTransformation(201);
        await CheckImage(reader.ReadSurface(211), revolution, transform, Math.PI / 2, .5);
        await CheckImage(reader.ReadSurface(212), extrusion, transform, .5, .5);
    }

    /// <summary>Composes nested replicas in order and preserves periodic copies of the circular chart.</summary>
    [Test]
    public async Task Should_compose_nested_swept_replicas_in_the_original_charts()
    {
        var reader = Read(TurnedReplicas(2) + """
            #210=CARTESIAN_POINT('',(1.,2.,3.));
            #211=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',$,$,#210,0.5,$);
            #212=SURFACE_REPLICA('',#202,#211);
            #213=SURFACE_REPLICA('',#203,#211);
            """);
        var revolution = (PlacedRevolutionSurface3d)reader.ReadSurface(212);
        var extrusion = (LinearExtrusionSurface3d)reader.ReadSurface(213);
        await Assert.That(((Circle3d)revolution.Profile).Radius).IsEqualTo(2d);
        await Assert.That(((Circle3d)extrusion.Profile).Radius).IsEqualTo(3d);
        await Assert.That(revolution.Placement).IsEqualTo(Transform3d.Identity);
        var transform = reader.ReadTransformation(201).Then(reader.ReadTransformation(211));
        await CheckImage(reader.ReadSurface(10), revolution, transform, Math.Tau + .4, -Math.Tau + .6);
        await CheckImage(reader.ReadSurface(13), extrusion, transform, -Math.Tau + .7, .35);
    }

    /// <summary>Refuses a finite placement when baking the world chart destroys a representable radial offset.</summary>
    [Test]
    [Arguments("2.3283064365386962890625E-10", -32)]
    [Arguments("7.450580596923828125E-9", -27)]
    public async Task Should_refuse_revolution_offset_cancellation_at_a_legal_world_coordinate(string scale, int exponent)
    {
        var reader = Read($"""
            #200=CARTESIAN_POINT('',(100000000.,0.,0.));
            #201=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',$,$,#200,{scale},$);
            #202=SURFACE_REPLICA('',#10,#201);
            #203=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',$,$,#1,{scale},$);
            #204=SURFACE_REPLICA('',#10,#203);
            """);
        var parent = reader.ReadSurface(10);
        var point = reader.ReadTransformation(201).Transform(parent.Evaluate(Math.PI / 2, 0));
        await Assert.That(point.Y).IsEqualTo(12 * Math.ScaleB(1, exponent));
        await Assert.That(() => reader.ReadSurface(202)).Throws<StepGeometryException>()
            .WithMessageMatching("*#202*local profile offsets*");
        await CheckImage(parent, reader.ReadSurface(204), reader.ReadTransformation(203), Math.PI / 2, 0, 1e-22);
    }

    /// <summary>Checks the interior of a line or spline when individually representable offsets hide a lost radius.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_refuse_a_revolution_that_cannot_resolve_the_profile_between_its_controls(bool spline)
    {
        var reader = Read("""
            #200=CARTESIAN_POINT('',(100000000.,0.,0.));
            #201=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',$,$,#200,7.450580596923828125E-9,$);
            #202=VECTOR('',#3,1.);
            #203=LINE('',#1,#202);
            #204=B_SPLINE_CURVE_WITH_KNOTS('',1,(#1,#14),.UNSPECIFIED.,.F.,.F.,(2,2),(0.,1.),.UNSPECIFIED.);
            #205=SURFACE_OF_REVOLUTION('',#203,#9);
            #206=SURFACE_OF_REVOLUTION('',#204,#9);
            #207=SURFACE_REPLICA('',#205,#201);
            #208=SURFACE_REPLICA('',#206,#201);
            #209=CARTESIAN_POINT('',(0.,2.,0.));
            #210=VECTOR('',#5,1.);
            #211=LINE('',#1,#210);
            #212=B_SPLINE_CURVE_WITH_KNOTS('',1,(#1,#209),.UNSPECIFIED.,.F.,.F.,(2,2),(0.,1.),.UNSPECIFIED.);
            #213=SURFACE_OF_REVOLUTION('',#211,#9);
            #214=SURFACE_OF_REVOLUTION('',#212,#9);
            #215=SURFACE_REPLICA('',#213,#201);
            #216=SURFACE_REPLICA('',#214,#201);
            """);

        var placement = reader.ReadTransformation(201);
        var original = reader.ReadSurface(spline ? 206UL : 205UL);
        var refused = spline ? 208UL : 207UL;
        var parameter = spline ? .25 : .5;
        var expected = placement.Transform(original.Evaluate(Math.PI / 2, parameter));
        await Assert.That(expected.Y).IsEqualTo(Math.ScaleB(1, -28));
        await Assert.That(() => reader.ReadSurface(refused)).Throws<StepGeometryException>()
            .WithMessageMatching($"*#{refused}*local profile offsets*");

        // The same X translation does not affect a profile that varies only in Y.
        await CheckImage(reader.ReadSurface(spline ? 214UL : 213UL), reader.ReadSurface(spline ? 216UL : 215UL),
            placement, 0, parameter, 1e-22);
    }

    /// <summary>Refuses a nonzero displacement whose component rounding changes its direction or speed.</summary>
    [Test]
    public async Task Should_distinguish_lossy_and_exact_subnormal_displacements()
    {
        var reader = Read("""
            #200=DIRECTION('',(0.,1.,1.));
            #201=VECTOR('',#200,1.);
            #202=SURFACE_OF_LINEAR_EXTRUSION('',#11,#201);
            #203=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',$,$,#1,4.9406564584124654E-324,$);
            #204=SURFACE_REPLICA('',#202,#203);
            #205=SURFACE_REPLICA('',#13,#203);
            """);
        await Assert.That(() => reader.ReadSurface(204)).Throws<StepGeometryException>()
            .WithMessageMatching("*#204*extrusion displacement*scaled components*");
        var axial = (LinearExtrusionSurface3d)reader.ReadSurface(205);
        await Assert.That(axial.TranslationPerUnit).IsEqualTo(new Vector3d(0, 0, 4 * double.Epsilon));
        await Assert.That(axial.Evaluate(0, 8).Z).IsEqualTo(32 * double.Epsilon);
    }

    /// <summary>Refuses a positive scale when the stored circle radius or the extrusion displacement vanishes.</summary>
    [Test]
    [Arguments(204, "radius")]
    [Arguments(57, "extrusion displacement")]
    public async Task Should_refuse_an_unrepresentable_swept_replica(int parent, string reason)
    {
        var reader = Read($"""
            #201=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',$,$,#1,4.9406564584124654E-324,$);
            #202=SURFACE_REPLICA('',#{parent},#201);
            #203=CIRCLE('',#4,0.25);
            #204=SURFACE_OF_LINEAR_EXTRUSION('',#203,#12);
            """);
        await Assert.That(() => reader.ReadSurface(202)).Throws<StepGeometryException>()
            .WithMessageMatching($"*#202*{reason}*");
    }

    private static string TurnedReplicas(double scale) => FormattableString.Invariant($"""
        #200=CARTESIAN_POINT('',(5.,0.,0.));
        #201=CARTESIAN_TRANSFORMATION_OPERATOR_3D('','',#5,$,#200,{scale:0.0},#2);
        #202=SURFACE_REPLICA('',#10,#201);
        #203=SURFACE_REPLICA('',#13,#201);
        """);

    private static Point3d Inches(double x, double y, double z) =>
        new(x * MillimetersPerInch, y * MillimetersPerInch, z * MillimetersPerInch);

    private static async Task CheckImage(ISurface3d parent, ISurface3d replica, Transform3d transform,
        double u, double v, double tolerance = 1e-12)
    {
        var expected = parent.EvaluateWithDerivatives(u, v);
        var actual = replica.EvaluateWithDerivatives(u, v);
        await Assert.That(actual.Point.OffsetFrom(transform.Transform(expected.Point)).Length).IsLessThan(tolerance);
        await Assert.That(actual.DerivativeU.Subtract(transform.Transform(expected.DerivativeU)).Length).IsLessThan(tolerance);
        await Assert.That(actual.DerivativeV.Subtract(transform.Transform(expected.DerivativeV)).Length).IsLessThan(tolerance);
    }

    private static StepGeometryReader Read(string definitions, ulong? contextId = null)
    {
        var path = Path.Combine(AppContext.BaseDirectory, "Reference", "step_sweeps.stp");
        var fixture = File.ReadAllText(path);
        var dataEnd = fixture.LastIndexOf("ENDSEC;", StringComparison.Ordinal);
        return new(StepPart21.Parse(fixture.Insert(dataEnd, definitions + "\n")), contextId);
    }
}
