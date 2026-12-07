// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts swept curve replication in solidcore-step/src/read.rs and topology.rs.

using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepWrappedBSplineSweepReplicaTests
{
    /// <summary>Materializes the original spline basis for both sweep replicas and retains the parent STEP parameter units.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_move_the_untrimmed_polynomial_or_rational_spline_basis(bool rational)
    {
        var carrier = rational ? """
            #203=(B_SPLINE_CURVE(2,(#200,#201,#202),.UNSPECIFIED.,.F.,.F.)
            B_SPLINE_CURVE_WITH_KNOTS((3,3),(2.,6.),.UNSPECIFIED.) RATIONAL_B_SPLINE_CURVE((1.,2.,1.)));
            """ : "#203=B_SPLINE_CURVE_WITH_KNOTS('',2,(#200,#201,#202),.UNSPECIFIED.,.F.,.F.,(3,3),(2.,6.),.UNSPECIFIED.);";
        var reader = Read("""
            #200=CARTESIAN_POINT('',(4.,0.,0.));
            #201=CARTESIAN_POINT('',(6.,1.,2.));
            #202=CARTESIAN_POINT('',(5.,3.,5.));
            """ + carrier + """
            #204=TRIMMED_CURVE('',#203,(PARAMETER_VALUE(5.)),(PARAMETER_VALUE(3.)),.F.,.PARAMETER.);
            #205=CARTESIAN_POINT('',(5.,0.,0.));
            #206=CARTESIAN_TRANSFORMATION_OPERATOR_3D('','',#5,$,#205,2.,#2);
            #207=CURVE_REPLICA('',#204,#206);
            #208=SURFACE_OF_LINEAR_EXTRUSION('',#207,#12);
            #209=SURFACE_OF_REVOLUTION('',#207,#9);
            #210=CARTESIAN_POINT('',(-2.,1.,4.));
            #211=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',$,$,#210,2.,$);
            #212=SURFACE_REPLICA('',#208,#211);
            #213=SURFACE_REPLICA('',#209,#211);
            #220=CARTESIAN_POINT('',(4.,0.25));
            #221=LINE('',#220,#82);
            #222=DEFINITIONAL_REPRESENTATION('',(#221),#84);
            #223=PCURVE('',#212,#222);
            #224=CARTESIAN_POINT('',(90.,4.));
            #225=LINE('',#224,#82);
            #226=DEFINITIONAL_REPRESENTATION('',(#225),#84);
            #227=PCURVE('',#213,#226);
            """, contextId: 120);

        // At the middle knot-span coordinate the quadratic Bernstein weights are (1, 2, 1)/4.
        var sourcePoint = rational ? new Point3d(5.5, 7d / 6, 13d / 6) : new Point3d(5.25, 1.25, 2.25);
        var sourceDerivative = rational ? new Vector3d(1d / 6, .5, 5d / 6) : new Vector3d(.25, .75, 1.25);
        var raw = (LinearExtrusionSurface3d)reader.ReadSurface(208);
        await Assert.That((raw.Profile.DomainStart, raw.Profile.DomainEnd)).IsEqualTo((3d, 5d));
        await Assert.That(() => raw.Evaluate(2, 0)).Throws<ArgumentOutOfRangeException>();
        await Near(raw.EvaluateWithDerivatives(4, .5), Millimeters(5 - 2 * sourcePoint.Y, 2 * sourcePoint.X, 2 * sourcePoint.Z + 2),
            VectorMillimeters(2 * sourceDerivative.Y, -2 * sourceDerivative.X, -2 * sourceDerivative.Z), VectorMillimeters(0, 0, 4));

        var extrusion = (LinearExtrusionSurface3d)reader.ReadSurface(212);
        var revolution = (PlacedRevolutionSurface3d)reader.ReadSurface(213);
        foreach (var profile in new[] { (BSplineCurve)extrusion.Profile, (BSplineCurve)revolution.Profile })
        {
            await Assert.That(profile.Degree).IsEqualTo(2);
            await Assert.That(profile.Knots.ToArray().SequenceEqual(new double[] { 2, 2, 2, 6, 6, 6 })).IsTrue();
            double[] weights = rational ? [1, 2, 1] : [];
            await Assert.That(profile.Weights.ToArray().SequenceEqual(weights)).IsTrue();
            await Near(profile.ControlPoints[0], Millimeters(8, 17, 4));
            await Near(profile.ControlPoints[1], Millimeters(4, 25, 12));
            await Near(profile.ControlPoints[2], Millimeters(-4, 21, 24));
        }
        await Assert.That(revolution.ProfilePeriod).IsNull();
        await Assert.That(revolution.ProfileParameterFirst).IsFalse();
        await Near(extrusion.Evaluate(2, 0), Millimeters(8, 17, 4));
        var a = 8 - 4 * sourcePoint.Y;
        var b = 1 + 4 * sourcePoint.X;
        var c = 4 + 4 * sourcePoint.Z;
        var linearPoint = Millimeters(a, b, c + 4);
        var revolvedPoint = Millimeters(-1 - b, 3 + a, c);
        await Near(extrusion.EvaluateWithDerivatives(4, .5), linearPoint,
            VectorMillimeters(-4 * sourceDerivative.Y, 4 * sourceDerivative.X, 4 * sourceDerivative.Z), VectorMillimeters(0, 0, 8));
        await Near(revolution.EvaluateWithDerivatives(Math.PI / 2, 4), revolvedPoint,
            VectorMillimeters(-a - 2, 1 - b, 0), VectorMillimeters(-4 * sourceDerivative.X, -4 * sourceDerivative.Y, 4 * sourceDerivative.Z));

        var linearUv = reader.ReadParameterCurve(223);
        await Assert.That(linearUv.Evaluate(.25)).IsEqualTo(new Point2d(4, .5));
        await Near(linearUv.EvaluateOnSurface(.25), linearPoint);
        var angularUv = reader.ReadParameterCurve(227);
        var uv = angularUv.Evaluate(0);
        await Assert.That(uv.X).IsEqualTo(Math.PI / 2).Within(1e-14);
        await Assert.That(uv.Y).IsEqualTo(4d);
        await Near(angularUv.EvaluateOnSurface(0), revolvedPoint);
    }

    /// <summary>Checks the local interior precision of a short wrapped spline span with distinct mapped controls.</summary>
    [Test]
    public async Task Should_refuse_only_the_short_span_whose_active_coordinate_loses_precision()
    {
        var reader = Read("""
            #200=CARTESIAN_POINT('',(1048576.,0.,0.));
            #201=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',$,$,#200,5.9604644775390625E-8,$);
            #202=CARTESIAN_POINT('',(536870912.,0.,0.));
            #203=CARTESIAN_POINT('',(536870912.00390625,0.,0.));
            #204=CARTESIAN_POINT('',(536870912.,0.00390625,0.));
            #205=B_SPLINE_CURVE_WITH_KNOTS('',1,(#1,#202,#203),.UNSPECIFIED.,.F.,.F.,(2,1,2),(0.,1.,2.),.UNSPECIFIED.);
            #206=B_SPLINE_CURVE_WITH_KNOTS('',1,(#1,#202,#204),.UNSPECIFIED.,.F.,.F.,(2,1,2),(0.,1.,2.),.UNSPECIFIED.);
            #207=CURVE_REPLICA('',#205,#201);
            #208=CURVE_REPLICA('',#206,#201);
            #209=SURFACE_OF_LINEAR_EXTRUSION('',#207,#12);
            #210=SURFACE_OF_LINEAR_EXTRUSION('',#208,#12);
            #211=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',$,$,#1,1.,$);
            #212=SURFACE_REPLICA('',#209,#211);
            #213=SURFACE_REPLICA('',#210,#211);
            """);
        var authored = reader.ReadCurve(205);
        await Assert.That(authored.Evaluate(1.25).X - authored.Evaluate(1).X).IsEqualTo(Math.ScaleB(1, -10));
        var raw = ((LinearExtrusionSurface3d)reader.ReadSurface(209)).Profile;
        var first = raw.Evaluate(1).X;
        await Assert.That(raw.Evaluate(2).X).IsEqualTo(Math.BitIncrement(first));
        await Assert.That(raw.Evaluate(1.25).X).IsEqualTo(first);
        await Assert.That(() => reader.ReadSurface(212)).Throws<StepGeometryException>()
            .WithMessageMatching("*#207*local profile*precision*");

        var resolved = (LinearExtrusionSurface3d)reader.ReadSurface(213);
        var profile = (BSplineCurve)resolved.Profile;
        await Assert.That(profile.Knots.ToArray().SequenceEqual(new double[] { 0, 0, 1, 2, 2 })).IsTrue();
        await Assert.That(resolved.Evaluate(1.25, .5)).IsEqualTo(new Point3d(1048608, Math.ScaleB(1, -34), 2));
    }

    /// <summary>Preserves one-sided polynomial and rational spline endpoint tangents through either kind of sweep.</summary>
    [Test]
    [Arguments(false, false)]
    [Arguments(false, true)]
    [Arguments(true, false)]
    [Arguments(true, true)]
    public async Task Should_refuse_a_lost_tangent_component_even_when_the_control_points_stay_distinct(bool rational, bool reverse)
    {
        var nearSize = Math.ScaleB(1, -34);
        var resolvedSize = Math.ScaleB(1, -28);
        var reader = Read("""
            #200=CARTESIAN_POINT('',(32.,32.,0.));
            #201=CARTESIAN_POINT('',(5.82076609134674072265625E-11,5.82076609134674072265625E-11,0.));
            #202=CARTESIAN_POINT('',(3.7252902984619140625E-9,3.7252902984619140625E-9,0.));
            #203=CARTESIAN_POINT('',(1048576.,0.,0.));
            #204=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',$,$,#203,1.,$);
            """ + Curve(205, 201) + Curve(206, 202) + Curve(207, 1) + """
            #208=CURVE_REPLICA('',#205,#204);
            #209=CURVE_REPLICA('',#206,#204);
            #210=CURVE_REPLICA('',#207,#204);
            #211=SURFACE_OF_LINEAR_EXTRUSION('',#208,#12);
            #212=SURFACE_OF_REVOLUTION('',#208,#9);
            #213=SURFACE_OF_LINEAR_EXTRUSION('',#209,#12);
            #214=SURFACE_OF_REVOLUTION('',#209,#9);
            #215=SURFACE_OF_LINEAR_EXTRUSION('',#210,#12);
            #216=SURFACE_OF_REVOLUTION('',#210,#9);
            #217=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',$,$,#1,1.,$);
            #218=SURFACE_REPLICA('',#211,#217);
            #219=SURFACE_REPLICA('',#212,#217);
            #220=SURFACE_REPLICA('',#213,#217);
            #221=SURFACE_REPLICA('',#214,#217);
            #222=SURFACE_REPLICA('',#215,#217);
            #223=SURFACE_REPLICA('',#216,#217);
            """);

        var transform = reader.ReadTransformation(204);
        var movedOrigin = transform.Transform(default(Point3d));
        var movedNear = transform.Transform(new Point3d(nearSize, nearSize, 0));
        await Assert.That(movedNear.OffsetFrom(movedOrigin)).IsEqualTo(new Vector3d(0, nearSize, 0));
        var parameter = reverse ? 1d : 0d;
        var scale = (rational ? 4d : 2d) * (reverse ? -1 : 1);
        await CheckJet(reader.ReadSurface(211).EvaluateWithDerivatives(parameter, 0).DerivativeU, scale * nearSize);
        await CheckJet(reader.ReadSurface(212).EvaluateWithDerivatives(0, parameter).DerivativeV, scale * nearSize);
        await Assert.That(() => reader.ReadSurface(218)).Throws<StepGeometryException>()
            .WithMessageMatching("*#208*local profile tangent*precision*");
        await Assert.That(() => reader.ReadSurface(219)).Throws<StepGeometryException>()
            .WithMessageMatching("*#208*local profile tangent*precision*");

        await CheckJet(reader.ReadSurface(220).EvaluateWithDerivatives(parameter, 0).DerivativeU, scale * resolvedSize);
        await CheckJet(reader.ReadSurface(221).EvaluateWithDerivatives(0, parameter).DerivativeV, scale * resolvedSize);
        await Assert.That(reader.ReadSurface(222).EvaluateWithDerivatives(parameter, 0).DerivativeU).IsEqualTo(default(Vector3d));
        await Assert.That(reader.ReadSurface(223).EvaluateWithDerivatives(0, parameter).DerivativeV).IsEqualTo(default(Vector3d));

        string Curve(int id, int middle)
        {
            var controls = reverse ? $"#200,#{middle},#1" : $"#1,#{middle},#200";
            return rational ? $"""
                #{id}=(B_SPLINE_CURVE(2,({controls}),.UNSPECIFIED.,.F.,.F.)
                B_SPLINE_CURVE_WITH_KNOTS((3,3),(0.,1.),.UNSPECIFIED.) RATIONAL_B_SPLINE_CURVE((1.,2.,1.)));
                """ : $"#{id}=B_SPLINE_CURVE_WITH_KNOTS('',2,({controls}),.UNSPECIFIED.,.F.,.F.,(3,3),(0.,1.),.UNSPECIFIED.);";
        }

        static async Task CheckJet(Vector3d derivative, double coordinate)
        {
            var expected = new Vector3d(coordinate, coordinate, 0);
            await Assert.That(derivative.Subtract(expected).Length / expected.Length).IsLessThan(1e-9);
        }
    }

    /// <summary>Checks the outer placement's small tangent component for both direct and trimmed spline sweep profiles.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_refuse_a_lost_tangent_component_in_the_outer_surface_replica(bool wrapped)
    {
        var small = Math.ScaleB(1, -34);
        var resolved = Math.ScaleB(1, -28);
        var first = wrapped ? 207 : 205;
        var second = wrapped ? 208 : 206;
        var reader = Read($"""
            #200=CARTESIAN_POINT('',(5.82076609134674072265625E-11,1.,0.));
            #201=CARTESIAN_POINT('',(3.7252902984619140625E-9,1.,0.));
            #202=CARTESIAN_POINT('',(32.,32.,0.));
            #203=CARTESIAN_POINT('',(1048576.,0.,0.));
            #204=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',$,$,#203,1.,$);
            #205=B_SPLINE_CURVE_WITH_KNOTS('',2,(#1,#200,#202),.UNSPECIFIED.,.F.,.F.,(3,3),(0.,1.),.UNSPECIFIED.);
            #206=B_SPLINE_CURVE_WITH_KNOTS('',2,(#1,#201,#202),.UNSPECIFIED.,.F.,.F.,(3,3),(0.,1.),.UNSPECIFIED.);
            #207=TRIMMED_CURVE('',#205,(PARAMETER_VALUE(0.)),(PARAMETER_VALUE(0.75)),.T.,.PARAMETER.);
            #208=TRIMMED_CURVE('',#206,(PARAMETER_VALUE(0.)),(PARAMETER_VALUE(0.75)),.T.,.PARAMETER.);
            #209=SURFACE_OF_LINEAR_EXTRUSION('',#{first},#12);
            #210=SURFACE_OF_REVOLUTION('',#{first},#9);
            #211=SURFACE_OF_LINEAR_EXTRUSION('',#{second},#12);
            #212=SURFACE_OF_REVOLUTION('',#{second},#9);
            #213=SURFACE_REPLICA('',#209,#204);
            #214=SURFACE_REPLICA('',#210,#204);
            #215=SURFACE_REPLICA('',#211,#204);
            #216=SURFACE_REPLICA('',#212,#204);
            """);

        var transform = reader.ReadTransformation(204);
        await Assert.That(transform.Transform(new Point3d(small, 1, 0)).OffsetFrom(transform.Transform(default(Point3d))))
            .IsEqualTo(new Vector3d(0, 1, 0));
        var rawDerivative = new Vector3d(2 * small, 2, 0);
        await Assert.That(reader.ReadSurface(209).EvaluateWithDerivatives(0, 0).DerivativeU).IsEqualTo(rawDerivative);
        await Assert.That(reader.ReadSurface(210).EvaluateWithDerivatives(0, 0).DerivativeV).IsEqualTo(rawDerivative);
        await Assert.That(() => reader.ReadSurface(213)).Throws<StepGeometryException>()
            .WithMessageMatching("*#213*local profile tangent*precision*");
        await Assert.That(() => reader.ReadSurface(214)).Throws<StepGeometryException>()
            .WithMessageMatching("*#214*local profile tangent*precision*");

        var extrusion = (LinearExtrusionSurface3d)reader.ReadSurface(215);
        var revolution = (PlacedRevolutionSurface3d)reader.ReadSurface(216);
        var expected = new Vector3d(2 * resolved, 2, 0);
        await Assert.That(extrusion.EvaluateWithDerivatives(0, 0).DerivativeU).IsEqualTo(expected);
        await Assert.That(revolution.EvaluateWithDerivatives(0, 0).DerivativeV).IsEqualTo(expected);
        await Assert.That(extrusion.Profile.DomainEnd).IsEqualTo(1d);
        await Assert.That(revolution.Profile.DomainEnd).IsEqualTo(1d);
    }

    /// <summary>Retains the one-sided spline derivative when an axis of the rotated tangent cancels.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_preserve_a_canceled_rotated_tangent_in_either_replica(bool outer)
    {
        var profile = outer ? 204 : 207;
        var operation = outer ? 205 : 206;
        var reader = Read($"""
            #200=DIRECTION('',(3.,4.,0.));
            #201=DIRECTION('',(-4.,3.,0.));
            #202=CARTESIAN_POINT('',(4.,3.,1.));
            #203=CARTESIAN_POINT('',(2.,1.,0.));
            #204=B_SPLINE_CURVE_WITH_KNOTS('',2,(#1,#202,#203),.UNSPECIFIED.,.F.,.F.,(3,3),(0.,1.),.UNSPECIFIED.);
            #205=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',$,#200,#201,#212,1.,#2);
            #206=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',$,$,#1,1.,$);
            #207=CURVE_REPLICA('',#204,#205);
            #208=SURFACE_OF_LINEAR_EXTRUSION('',#{profile},#12);
            #209=SURFACE_OF_REVOLUTION('',#{profile},#9);
            #210=SURFACE_REPLICA('',#208,#{operation});
            #211=SURFACE_REPLICA('',#209,#{operation});
            #212=CARTESIAN_POINT('',(8.,0.,0.));
            """);

        // The ideal frame maps (4, 3, 1) to (0, 5, 1). The clamped quadratic doubles that first difference.
        var expected = new Vector3d(0, 10, 2);
        var extrusion = (LinearExtrusionSurface3d)reader.ReadSurface(210);
        var revolution = (PlacedRevolutionSurface3d)reader.ReadSurface(211);
        await Assert.That(extrusion.Profile is BSplineCurve).IsTrue();
        await Assert.That(revolution.Profile is BSplineCurve).IsTrue();
        await Near(extrusion.Evaluate(0, 0), new Point3d(8, 0, 0));
        await Near(revolution.Evaluate(0, 0), new Point3d(8, 0, 0));
        await Assert.That(extrusion.EvaluateWithDerivatives(0, 0).DerivativeU.Subtract(expected).Length).IsLessThan(1e-13);
        await Assert.That(revolution.EvaluateWithDerivatives(0, 0).DerivativeV.Subtract(expected).Length).IsLessThan(1e-13);
    }

    /// <summary>Refuses an improper placement at the inner spline replica.</summary>
    [Test]
    public async Task Should_refuse_a_reflected_wrapped_spline_profile()
    {
        var reader = Read("""
            #200=DIRECTION('',(0.,-1.,0.));
            #201=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',$,#3,#200,#1,1.,#2);
            #202=CURVE_REPLICA('',#70,#201);
            #203=SURFACE_OF_REVOLUTION('',#202,#9);
            #204=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',$,$,#1,1.,$);
            #205=SURFACE_REPLICA('',#203,#204);
            """);
        await Near(reader.ReadSurface(203).Evaluate(0, 1), new Point3d(1, -1, 1));
        await Assert.That(() => reader.ReadSurface(205)).Throws<NotSupportedException>()
            .WithMessageMatching("*#202*mirrors a wrapped sweep profile*");
    }

    private static async Task Near((Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) actual,
        Point3d point, Vector3d u, Vector3d v)
    {
        await Near(actual.Point, point);
        await Assert.That(actual.DerivativeU.Subtract(u).Length).IsLessThan(1e-11);
        await Assert.That(actual.DerivativeV.Subtract(v).Length).IsLessThan(1e-11);
    }

    private static async Task Near(Point3d actual, Point3d expected) =>
        await Assert.That(actual.OffsetFrom(expected).Length).IsLessThan(1e-11);

    private static Point3d Millimeters(double x, double y, double z) => new(25.4 * x, 25.4 * y, 25.4 * z);

    private static Vector3d VectorMillimeters(double x, double y, double z) => new(25.4 * x, 25.4 * y, 25.4 * z);

    private static StepGeometryReader Read(string definitions, ulong? contextId = null)
    {
        var path = Path.Combine(AppContext.BaseDirectory, "Reference", "step_sweeps.stp");
        var fixture = File.ReadAllText(path);
        return new(StepPart21.Parse(fixture.Insert(fixture.LastIndexOf("ENDSEC;", StringComparison.Ordinal), definitions + "\n")), contextId);
    }
}
