// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the ordered polyline case of solidcore-step/src/topology.rs::replicate and read.rs::replicate_surface.

using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepWrappedPolylineSweepReplicaTests
{
    [Test]
    public async Task Should_move_both_sweeps_with_the_original_station_order_and_repeat()
    {
        var reader = Read("""
            #200=CARTESIAN_POINT('',(2.,1.,1.));
            #201=POLYLINE('',(#1,#14,#14,#200));
            #202=TRIMMED_CURVE('',#201,(PARAMETER_VALUE(2.5)),(PARAMETER_VALUE(0.5)),.F.,.PARAMETER.);
            #203=CARTESIAN_POINT('',(5.,0.,0.));
            #204=CARTESIAN_TRANSFORMATION_OPERATOR_3D('','',#5,$,#203,2.,#2);
            #205=CURVE_REPLICA('',#202,#204);
            #206=CARTESIAN_POINT('',(1.,2.,3.));
            #207=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',$,$,#206,0.5,$);
            #208=CURVE_REPLICA('',#205,#207);
            #209=SURFACE_OF_LINEAR_EXTRUSION('',#208,#12);
            #210=SURFACE_OF_REVOLUTION('',#208,#9);
            #211=CARTESIAN_POINT('',(-2.,1.,4.));
            #212=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',$,$,#211,2.,$);
            #213=SURFACE_REPLICA('',#209,#212);
            #214=SURFACE_REPLICA('',#210,#212);
            """);
        var raw = (LinearExtrusionSurface3d)reader.ReadSurface(209);
        await Assert.That((raw.Profile.DomainStart, raw.Profile.DomainEnd)).IsEqualTo((.5, 2.5));
        await Assert.That(() => raw.Evaluate(3, .5)).Throws<ArgumentOutOfRangeException>();

        var extrusion = (LinearExtrusionSurface3d)reader.ReadSurface(213);
        var revolution = (PlacedRevolutionSurface3d)reader.ReadSurface(214);
        var profile = (Polyline3d)extrusion.Profile;
        Point3d[] expected = [new(5, 5, 10), new(5, 9, 10), new(5, 9, 10), new(3, 9, 12)];
        await Assert.That(profile.Points.SequenceEqual(expected)).IsTrue();
        await Assert.That(((Polyline3d)revolution.Profile).Points.SequenceEqual(expected)).IsTrue();
        await Assert.That((profile.DomainStart, profile.DomainEnd)).IsEqualTo((0d, 3d));
        await Assert.That(revolution.ProfilePeriod).IsNull();
        await Assert.That(revolution.ProfileParameterFirst).IsFalse();
        await Assert.That(profile.EvaluateJet(2, SplineKnotSide.Left).FirstDerivative).IsEqualTo(default(Vector3d));
        await Assert.That(profile.EvaluateJet(2, SplineKnotSide.Right).FirstDerivative).IsEqualTo(new Vector3d(-2, 0, 2));
        await Near(extrusion.EvaluateWithDerivatives(2.25, .5), new(4.5, 9, 14.5), new(-2, 0, 2), new(0, 0, 8));
        await Near(revolution.EvaluateWithDerivatives(Math.PI / 2, 2.25),
            new(-10, 7.5, 10.5), new(-6.5, -8, 0), new(0, -2, 2));
        await Near(raw.EvaluateWithDerivatives(.5, .5), new(3, 4, 5.5), new(1, 0, -1), new(0, 0, 4));
    }

    /// <summary>Verifies that exact affine cancellation retains the rotated polyline and its stations.</summary>
    [Test]
    public async Task Should_keep_a_rotated_segment_when_the_placement_cancels_exactly()
    {
        var reader = Read("""
            #200=CARTESIAN_POINT('',(1048576.,4.,0.));
            #201=CARTESIAN_POINT('',(1048577.,4.,1.));
            #202=POLYLINE('',(#200,#201));
            #203=CARTESIAN_POINT('',(0.,-1048576.,0.));
            #204=CARTESIAN_TRANSFORMATION_OPERATOR_3D('','',#5,$,#203,1.,#2);
            #205=CURVE_REPLICA('',#202,#204);
            #206=SURFACE_OF_LINEAR_EXTRUSION('',#205,#12);
            #207=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',$,$,#1,1.,$);
            #208=SURFACE_REPLICA('',#206,#207);
            """);
        var raw = (LinearExtrusionSurface3d)reader.ReadSurface(206);
        var resolved = (LinearExtrusionSurface3d)reader.ReadSurface(208);
        var profile = (Polyline3d)resolved.Profile;
        Point3d[] expected = [new(-4, 0, 0), new(-4, 1, 1)];
        await Assert.That(profile.Points.SequenceEqual(expected)).IsTrue();
        await Assert.That((profile.DomainStart, profile.DomainEnd)).IsEqualTo((0d, 1d));

        var expectedPoint = new Point3d(-4, .25, 2.25);
        await Assert.That(raw.Evaluate(.25, .5)).IsEqualTo(expectedPoint);
        await Near(resolved.EvaluateWithDerivatives(.25, .5), expectedPoint, new(0, 1, 1), new(0, 0, 4));
    }

    [Test]
    public async Task Should_refuse_loss_between_distinct_endpoints_of_an_inner_short_span()
    {
        var reader = Read("""
            #200=CARTESIAN_POINT('',(1048576.,0.,0.));
            #201=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',$,$,#200,5.9604644775390625E-8,$);
            #202=CARTESIAN_POINT('',(536870912.,0.,0.));
            #203=CARTESIAN_POINT('',(536870912.00390625,0.,0.));
            #204=CARTESIAN_POINT('',(536870912.,0.00390625,0.));
            #205=POLYLINE('',(#1,#202,#203));
            #206=POLYLINE('',(#1,#202,#204));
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
        var profile = (Polyline3d)resolved.Profile;
        await Assert.That(profile.DomainEnd).IsEqualTo(2d);
        await Assert.That(profile.Points[2].Y).IsEqualTo(Math.ScaleB(1, -32));
        await Assert.That(resolved.Evaluate(1.25, .5)).IsEqualTo(new Point3d(1048608, Math.ScaleB(1, -34), 2));
    }

    [Test]
    public async Task Should_refuse_collapsed_nonadjacent_source_vertices()
    {
        var reader = Read("""
            #200=CARTESIAN_POINT('',(1048576.,0.,0.));
            #201=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',$,$,#200,5.9604644775390625E-8,$);
            #202=CARTESIAN_POINT('',(536870912.,1.,0.));
            #203=CARTESIAN_POINT('',(0.0009765625,0.,0.));
            #204=CARTESIAN_POINT('',(0.,0.0009765625,0.));
            #205=POLYLINE('',(#1,#202,#203));
            #206=POLYLINE('',(#1,#202,#204));
            #207=CURVE_REPLICA('',#205,#201);
            #208=CURVE_REPLICA('',#206,#201);
            #209=SURFACE_OF_LINEAR_EXTRUSION('',#207,#12);
            #210=SURFACE_OF_LINEAR_EXTRUSION('',#208,#12);
            #211=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',$,$,#1,1.,$);
            #212=SURFACE_REPLICA('',#209,#211);
            #213=SURFACE_REPLICA('',#210,#211);
            """);
        var authored = reader.ReadCurve(205);
        await Assert.That(authored.Evaluate(2).X - authored.Evaluate(0).X).IsEqualTo(Math.ScaleB(1, -10));
        var raw = ((LinearExtrusionSurface3d)reader.ReadSurface(209)).Profile;
        await Assert.That(raw.Evaluate(1).X - raw.Evaluate(0).X).IsEqualTo(32d);
        await Assert.That(raw.Evaluate(2)).IsEqualTo(raw.Evaluate(0));
        await Assert.That(() => reader.ReadSurface(212)).Throws<StepGeometryException>()
            .WithMessageMatching("*#207*Distinct vertices collapse*");

        var resolved = (LinearExtrusionSurface3d)reader.ReadSurface(213);
        var profile = (Polyline3d)resolved.Profile;
        await Assert.That(profile.DomainEnd).IsEqualTo(2d);
        await Assert.That(profile.Points[2]).IsEqualTo(new Point3d(1048576, Math.ScaleB(1, -34), 0));
    }

    private static async Task Near((Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) actual,
        Point3d point, Vector3d u, Vector3d v)
    {
        await Assert.That(actual.Point.OffsetFrom(point).Length).IsLessThan(1e-12);
        await Assert.That(actual.DerivativeU.Subtract(u).Length).IsLessThan(1e-12);
        await Assert.That(actual.DerivativeV.Subtract(v).Length).IsLessThan(1e-12);
    }

    private static StepGeometryReader Read(string definitions)
    {
        var path = Path.Combine(AppContext.BaseDirectory, "Reference", "step_sweeps.stp");
        var fixture = File.ReadAllText(path);
        return new(StepPart21.Parse(fixture.Insert(fixture.LastIndexOf("ENDSEC;", StringComparison.Ordinal), definitions + "\n")));
    }
}
