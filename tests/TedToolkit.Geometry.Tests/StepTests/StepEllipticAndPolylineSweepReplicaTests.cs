// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the analytic sweep law in solidcore-step/src/geom_tests.rs and the ellipse and polyline
// branches of solidcore-step/src/topology.rs::replicate.

using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepEllipticAndPolylineSweepReplicaTests
{
    private const string Sweeps = """
        #200=CARTESIAN_POINT('',(5.,0.,0.));
        #201=CARTESIAN_TRANSFORMATION_OPERATOR_3D('','',#5,$,#200,2.,#2);
        #202=ELLIPSE('',#7,4.,2.);
        #203=ELLIPSE('',#4,4.,2.);
        #204=CARTESIAN_POINT('',(2.,1.,1.));
        #205=POLYLINE('',(#1,#14,#14,#204));
        #206=SURFACE_OF_REVOLUTION('',#202,#9);
        #207=SURFACE_OF_LINEAR_EXTRUSION('',#203,#12);
        #208=SURFACE_OF_REVOLUTION('',#205,#9);
        #209=SURFACE_OF_LINEAR_EXTRUSION('',#205,#12);
        #210=SURFACE_REPLICA('',#206,#201);
        #211=SURFACE_REPLICA('',#207,#201);
        #212=SURFACE_REPLICA('',#208,#201);
        #213=SURFACE_REPLICA('',#209,#201);
        """;

    /// <summary>Moves both ellipse semiaxes, angular derivatives, and periodic charts through two surface replicas.</summary>
    [Test]
    public async Task Should_preserve_ellipse_geometry_across_wrapped_angles_and_nested_replicas()
    {
        var reader = Read(Sweeps + """
            #220=CARTESIAN_POINT('',(1.,2.,3.));
            #221=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',$,$,#220,0.5,$);
            #222=SURFACE_REPLICA('',#210,#221);
            #223=SURFACE_REPLICA('',#211,#221);
            """);
        var revolution = (PlacedRevolutionSurface3d)reader.ReadSurface(210);
        var extrusion = (LinearExtrusionSurface3d)reader.ReadSurface(211);
        var revProfile = (Ellipse3d)revolution.Profile;
        var extProfile = (Ellipse3d)extrusion.Profile;
        await Assert.That((revProfile.XRadius, revProfile.YRadius)).IsEqualTo((8d, 4d));
        await Assert.That((extProfile.XRadius, extProfile.YRadius)).IsEqualTo((8d, 4d));
        await Assert.That(revolution.ProfilePeriod).IsEqualTo((double?)Math.Tau);
        await Assert.That(revolution.Placement).IsEqualTo(Transform3d.Identity);

        var r = revolution.EvaluateWithDerivatives(Math.Tau + Math.PI / 2, Math.PI / 3 - Math.Tau);
        await Near(r.Point, new(-19, 0, -2 * Math.Sqrt(3)));
        await Near(r.DerivativeU, new(0, -24, 0));
        await Near(r.DerivativeV, new(4 * Math.Sqrt(3), 0, -2));
        var e = extrusion.EvaluateWithDerivatives(Math.PI / 2 - Math.Tau, .5);
        await Near(e.Point, new(1, 0, 4));
        await Near(e.DerivativeU, new(0, -8, 0));
        await Near(e.DerivativeV, new(0, 0, 8));

        var nestedRevolution = (PlacedRevolutionSurface3d)reader.ReadSurface(222);
        var nestedExtrusion = (LinearExtrusionSurface3d)reader.ReadSurface(223);
        await Assert.That(((Ellipse3d)nestedRevolution.Profile).XRadius).IsEqualTo(4d);
        await Assert.That(((Ellipse3d)nestedExtrusion.Profile).YRadius).IsEqualTo(2d);
        await Near(nestedRevolution.Evaluate(Math.PI / 2 - Math.Tau, Math.PI / 3 + Math.Tau), new(-8.5, 2, 3 - Math.Sqrt(3)));
        await Near(nestedExtrusion.Evaluate(Math.PI / 2 + Math.Tau, .5), new(1.5, 2, 5));
    }

    /// <summary>Preserves ordered polyline vertices, zero-length spans, and derivatives in segment-index units.</summary>
    [Test]
    public async Task Should_move_polyline_vertices_and_their_segment_chart()
    {
        var reader = Read(Sweeps + """
            #220=CARTESIAN_POINT('',(1.,2.,3.));
            #221=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',$,$,#220,0.5,$);
            #222=SURFACE_REPLICA('',#213,#221);
            """);
        var revolution = (PlacedRevolutionSurface3d)reader.ReadSurface(212);
        var extrusion = (LinearExtrusionSurface3d)reader.ReadSurface(213);
        Point3d[] expected = [new(5, 0, 0), new(5, 4, 0), new(5, 4, 0), new(3, 4, 2)];
        await Assert.That(((Polyline3d)revolution.Profile).Points.SequenceEqual(expected)).IsTrue();
        await Assert.That(((Polyline3d)extrusion.Profile).Points.SequenceEqual(expected)).IsTrue();
        await Assert.That(revolution.ProfileDomain).IsEqualTo(new ParameterInterval(0, 3));
        await Assert.That(revolution.ProfilePeriod).IsNull();
        await Assert.That(extrusion.Profile.EvaluateJet(1.5, SplineKnotSide.Right).FirstDerivative).IsEqualTo(default(Vector3d));

        var r = revolution.EvaluateWithDerivatives(Math.PI / 2, 2.25);
        await Near(r.Point, new(1, -.5, .5));
        await Near(r.DerivativeU, new(.5, -4, 0));
        await Near(r.DerivativeV, new(0, -2, 2));
        var e = extrusion.EvaluateWithDerivatives(2.25, .5);
        await Near(e.Point, new(4.5, 4, 4.5));
        await Near(e.DerivativeU, new(-2, 0, 2));
        await Near(e.DerivativeV, new(0, 0, 8));
        var nested = (LinearExtrusionSurface3d)reader.ReadSurface(222);
        await Assert.That(((Polyline3d)nested.Profile).DomainEnd).IsEqualTo(3d);
        await Near(nested.Evaluate(2.25, .5), new(3.25, 4, 5.25));
    }

    /// <summary>Converts ellipse and revolution angles in degrees while leaving polyline indices and extrusion stations unscaled.</summary>
    [Test]
    public async Task Should_lift_swept_replica_pcurves_in_inches_and_degrees()
    {
        var reader = Read(Sweeps + """
            #220=PCURVE('',#211,#85);
            #221=CARTESIAN_POINT('',(90.,2.));
            #222=LINE('',#221,#82);
            #223=DEFINITIONAL_REPRESENTATION('',(#222),#84);
            #224=PCURVE('',#212,#223);
            #225=CARTESIAN_POINT('',(2.25,0.25));
            #226=LINE('',#225,#82);
            #227=DEFINITIONAL_REPRESENTATION('',(#226),#84);
            #228=PCURVE('',#213,#227);
            #229=RECTANGULAR_TRIMMED_SURFACE('',#212,0.,180.,0.25,2.75,.T.,.T.);
            """, 120);
        var ellipse = reader.ReadParameterCurve(220);
        var revolved = reader.ReadParameterCurve(224);
        var extruded = reader.ReadParameterCurve(228);
        await Assert.That(ellipse.Evaluate(.25).X).IsEqualTo(Math.PI / 2).Within(1e-14);
        await Assert.That(ellipse.Evaluate(.25).Y).IsEqualTo(.5).Within(1e-14);
        await Assert.That(revolved.Evaluate(.25).X).IsEqualTo(Math.PI / 2).Within(1e-14);
        await Assert.That(revolved.Evaluate(.25).Y).IsEqualTo(2.25).Within(1e-14);
        await Assert.That(extruded.Evaluate(.25).X).IsEqualTo(2.25).Within(1e-14);
        await Assert.That(extruded.Evaluate(.25).Y).IsEqualTo(.5).Within(1e-14);
        await Near(ellipse.EvaluateOnSurface(.25), Inches(1, 0, 4), 1e-10);
        await Near(revolved.EvaluateOnSurface(.25), Inches(1, -.5, .5), 1e-10);
        await Near(extruded.EvaluateOnSurface(.25), Inches(4.5, 4, 4.5), 1e-10);
        var trim = (StepRectangularTrimmedSurface)reader.ReadSurface(229);
        await Assert.That(trim.SecondCorner.X).IsEqualTo(Math.PI).Within(1e-14);
        await Assert.That(trim.SecondCorner.Y).IsEqualTo(2.75).Within(1e-14);
    }

    /// <summary>Rejects a lost minor-axis interior sample while accepting the same shift along a resolved major axis.</summary>
    [Test]
    public async Task Should_check_ellipse_resolution_per_cartesian_axis()
    {
        var reader = Read("""
            #200=CARTESIAN_POINT('',(0.,1048576.,0.));
            #201=CARTESIAN_POINT('',(1048576.,0.,0.));
            #202=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',$,$,#200,5.9604644775390625E-8,$);
            #203=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',$,$,#201,5.9604644775390625E-8,$);
            #204=ELLIPSE('',#4,536870912.,0.00390625);
            #205=SURFACE_OF_REVOLUTION('',#204,#9);
            #206=SURFACE_REPLICA('',#205,#202);
            #207=SURFACE_REPLICA('',#205,#203);
            """);
        var parent = reader.ReadSurface(205);
        var expected = reader.ReadTransformation(202).Transform(parent.Evaluate(Math.PI / 2, Math.PI / 6));
        await Assert.That(expected.X).IsEqualTo(-Math.ScaleB(1, -33)).Within(1e-13);
        await Assert.That(() => reader.ReadSurface(206)).Throws<StepGeometryException>()
            .WithMessageMatching("*#206*local profile offsets*");
        var resolved = (PlacedRevolutionSurface3d)reader.ReadSurface(207);
        await Assert.That(((Ellipse3d)resolved.Profile).YRadius).IsEqualTo(Math.ScaleB(1, -32));
        await Near(resolved.Evaluate(Math.PI / 2, 0), new(1048576, 32, 0), 1e-9);
    }

    /// <summary>Checks the short second polyline span independently of a long first span and a constant coordinate.</summary>
    [Test]
    public async Task Should_check_each_polyline_segments_active_variation()
    {
        var reader = Read("""
            #200=CARTESIAN_POINT('',(1048576.,0.,0.));
            #201=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',$,$,#200,5.9604644775390625E-8,$);
            #202=CARTESIAN_POINT('',(536870912.,0.,0.));
            #203=CARTESIAN_POINT('',(536870912.00390625,0.,0.));
            #204=CARTESIAN_POINT('',(536870912.,0.00390625,0.));
            #205=POLYLINE('',(#1,#202,#203));
            #206=POLYLINE('',(#1,#202,#204));
            #207=SURFACE_OF_REVOLUTION('',#205,#9);
            #208=SURFACE_OF_REVOLUTION('',#206,#9);
            #209=SURFACE_REPLICA('',#207,#201);
            #210=SURFACE_REPLICA('',#208,#201);
            """);
        var expected = reader.ReadTransformation(201).Transform(reader.ReadSurface(207).Evaluate(Math.PI / 2, 1.25));
        // The endpoints differ by one world-coordinate ULP in X. The quarter station is still lost.
        await Assert.That(expected.Y).IsEqualTo(32 + Math.ScaleB(1, -34)).Within(1e-13);
        await Assert.That(() => reader.ReadSurface(209)).Throws<StepGeometryException>()
            .WithMessageMatching("*#209*local profile offsets*");
        var resolved = (PlacedRevolutionSurface3d)reader.ReadSurface(210);
        await Assert.That(((Polyline3d)resolved.Profile).DomainEnd).IsEqualTo(2d);
        await Near(resolved.Evaluate(Math.PI / 2, 1.25), new(1048576, 32, 0), 1e-9);
    }

    /// <summary>Distinguishes an exactly representable elliptic subnormal scale from a rounded semiaxis.</summary>
    [Test]
    public async Task Should_refuse_loss_of_semiaxis_proportion_without_rejecting_exact_subnormal_radii()
    {
        var reader = Read("""
            #200=ELLIPSE('',#4,2.,1.25);
            #201=ELLIPSE('',#4,2.,1.);
            #202=SURFACE_OF_LINEAR_EXTRUSION('',#200,#12);
            #203=SURFACE_OF_LINEAR_EXTRUSION('',#201,#12);
            #204=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',$,$,#1,4.9406564584124654E-324,$);
            #205=SURFACE_REPLICA('',#202,#204);
            #206=SURFACE_REPLICA('',#203,#204);
            """);
        await Assert.That(() => reader.ReadSurface(205)).Throws<StepGeometryException>()
            .WithMessageMatching("*#205*ellipse semiaxis*");
        var precise = (LinearExtrusionSurface3d)reader.ReadSurface(206);
        var profile = (Ellipse3d)precise.Profile;
        await Assert.That((profile.XRadius, profile.YRadius)).IsEqualTo((2 * double.Epsilon, double.Epsilon));
        await Assert.That(precise.Evaluate(0, .5)).IsEqualTo(new Point3d(2 * double.Epsilon, 0, 2 * double.Epsilon));
    }

    /// <summary>Rejects a rotated subnormal ellipse whose exact semiaxes cannot preserve their Cartesian components.</summary>
    [Test]
    public async Task Should_refuse_inexact_rotated_subnormal_ellipse_semiaxis_components()
    {
        var reader = Read("""
            #200=ELLIPSE('',#4,2.,1.);
            #201=SURFACE_OF_LINEAR_EXTRUSION('',#200,#12);
            #202=DIRECTION('',(1.,1.,0.));
            #203=DIRECTION('',(-1.,1.,0.));
            #204=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',$,#202,#203,#1,4.9406564584124654E-324,#2);
            #205=SURFACE_REPLICA('',#201,#204);
            """);
        var profile = ((LinearExtrusionSurface3d)reader.ReadSurface(201)).Profile;
        var point = profile.Evaluate(Math.PI / 6);
        // In epsilon units the rotated Y is (2 cos(pi/6) + sin(pi/6))/sqrt(2), which rounds to two.
        // Scaling each local ordinate first rounds the minor contribution to zero and leaves only one.
        await Assert.That(Math.Round((point.X + point.Y) / Math.Sqrt(2))).IsEqualTo(2d);
        await Assert.That(() => reader.ReadSurface(205)).Throws<StepGeometryException>()
            .WithMessageMatching("*#205*ellipse semiaxis*scaled components*");
    }

    private static async Task Near(Point3d observed, Point3d expected, double tolerance = 1e-12) =>
        await Assert.That(observed.OffsetFrom(expected).Length).IsLessThan(tolerance);

    private static async Task Near(Vector3d observed, Vector3d expected, double tolerance = 1e-12) =>
        await Assert.That(observed.Subtract(expected).Length).IsLessThan(tolerance);

    private static Point3d Inches(double x, double y, double z) => new(25.4 * x, 25.4 * y, 25.4 * z);

    private static StepGeometryReader Read(string definitions, ulong? contextId = null)
    {
        var path = Path.Combine(AppContext.BaseDirectory, "Reference", "step_sweeps.stp");
        var fixture = File.ReadAllText(path);
        return new(StepPart21.Parse(fixture.Insert(fixture.LastIndexOf("ENDSEC;", StringComparison.Ordinal), definitions + "\n")), contextId);
    }
}
