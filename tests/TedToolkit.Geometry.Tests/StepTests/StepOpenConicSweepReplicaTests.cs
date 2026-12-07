// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the swept replica and profile laws in solidcore-step/src/read.rs, topology.rs and eval.rs.

using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepOpenConicSweepReplicaTests
{
    private const string Sweeps = """
        #200=CARTESIAN_POINT('',(5.,0.,0.));
        #201=CARTESIAN_TRANSFORMATION_OPERATOR_3D('','',#5,$,#200,2.,#2);
        #202=HYPERBOLA('',#4,4.,2.);
        #203=PARABOLA('',#4,-2.);
        #204=SURFACE_OF_REVOLUTION('',#202,#9);
        #205=SURFACE_OF_LINEAR_EXTRUSION('',#202,#12);
        #206=SURFACE_OF_REVOLUTION('',#203,#9);
        #207=SURFACE_OF_LINEAR_EXTRUSION('',#203,#12);
        #208=SURFACE_REPLICA('',#204,#201);
        #209=SURFACE_REPLICA('',#205,#201);
        #210=SURFACE_REPLICA('',#206,#201);
        #211=SURFACE_REPLICA('',#207,#201);
        """;

    /// <summary>Preserves both open profile types, bounded domains, and original tangents in each swept chart.</summary>
    [Test]
    public async Task Should_move_hyperbolic_and_signed_parabolic_profiles_in_both_sweeps()
    {
        var reader = Read(Sweeps + """
            #220=CARTESIAN_POINT('',(1.,2.,3.));
            #221=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',$,$,#220,0.5,$);
            #222=SURFACE_REPLICA('',#209,#221);
            """);
        var hyperbolicRevolution = (PlacedRevolutionSurface3d)reader.ReadSurface(208);
        var hyperbolicExtrusion = (LinearExtrusionSurface3d)reader.ReadSurface(209);
        var parabolicRevolution = (PlacedRevolutionSurface3d)reader.ReadSurface(210);
        var parabolicExtrusion = (LinearExtrusionSurface3d)reader.ReadSurface(211);
        var hyperbola = (Hyperbola3d)hyperbolicRevolution.Profile;
        var parabola = (Parabola3d)parabolicExtrusion.Profile;
        await Assert.That((hyperbola.SemiAxis, hyperbola.SemiImaginaryAxis)).IsEqualTo((8d, 4d));
        await Assert.That(parabola.FocalDistance).IsEqualTo(4d);
        await Assert.That(((Hyperbola3d)hyperbolicExtrusion.Profile).Domain).IsEqualTo(hyperbola.Domain);
        await Assert.That(((Parabola3d)parabolicRevolution.Profile).Domain).IsEqualTo(parabola.Domain);
        await Assert.That(hyperbola.Domain).IsEqualTo(((PlacedRevolutionSurface3d)reader.ReadSurface(204)).ProfileDomain);
        await Assert.That(parabola.Domain).IsEqualTo(((Parabola3d)((LinearExtrusionSurface3d)reader.ReadSurface(207)).Profile).Domain);
        await Assert.That(hyperbolicRevolution.ProfilePeriod).IsNull();
        await Assert.That(parabolicRevolution.ProfilePeriod).IsNull();
        await Assert.That(hyperbolicRevolution.Placement).IsEqualTo(Transform3d.Identity);
        await Assert.That(() => hyperbolicRevolution.Evaluate(0, Math.BitIncrement(hyperbola.DomainEnd)))
            .Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => parabolicExtrusion.Evaluate(Math.BitIncrement(parabola.DomainEnd), 0))
            .Throws<ArgumentOutOfRangeException>();

        var t = Math.Log(2); // cosh(t) = 5/4 and sinh(t) = 3/4.
        await Near(hyperbolicRevolution.EvaluateWithDerivatives(Math.PI / 2, t),
            new(-5, -3, 0), new(3, -10, 0), new(-6, -5, 0));
        await Near(hyperbolicExtrusion.EvaluateWithDerivatives(t, .5),
            new(2, 10, 4), new(-5, 6, 0), new(0, 0, 8));
        await Near(parabolicRevolution.EvaluateWithDerivatives(Math.PI / 2, .5),
            new(6, 4, 0), new(-4, 1, 0), new(4, 8, 0));
        await Near(parabolicExtrusion.EvaluateWithDerivatives(.5, .5),
            new(9, -1, 4), new(8, -4, 0), new(0, 0, 8));
        var nested = (LinearExtrusionSurface3d)reader.ReadSurface(222);
        await Assert.That(((Hyperbola3d)nested.Profile).Domain).IsEqualTo(hyperbola.Domain);
        await Near(nested.Evaluate(t, .5), new(2, 7, 5));
    }

    /// <summary>Converts revolution angles and world lengths while retaining dimensionless open profile parameters.</summary>
    [Test]
    public async Task Should_keep_open_profile_parameters_plain_in_inches_and_degrees()
    {
        var reader = Read(Sweeps + """
            #220=CARTESIAN_POINT('',(90.,0.4431471805599453));
            #221=LINE('',#220,#82);
            #222=DEFINITIONAL_REPRESENTATION('',(#221),#84);
            #223=PCURVE('',#208,#222);
            #224=CARTESIAN_POINT('',(0.5,0.25));
            #225=LINE('',#224,#82);
            #226=DEFINITIONAL_REPRESENTATION('',(#225),#84);
            #227=PCURVE('',#211,#226);
            #228=RECTANGULAR_TRIMMED_SURFACE('',#208,45.,135.,-0.75,0.75,.T.,.T.);
            """, 120);
        var revolution = reader.ReadParameterCurve(223);
        var extrusion = reader.ReadParameterCurve(227);
        await Assert.That(revolution.Evaluate(.25).X).IsEqualTo(Math.PI / 2).Within(1e-14);
        await Assert.That(revolution.Evaluate(.25).Y).IsEqualTo(Math.Log(2)).Within(1e-14);
        await Assert.That(extrusion.Evaluate(.25)).IsEqualTo(new Point2d(.5, .5));
        await Near(revolution.EvaluateOnSurface(.25), new(-127, -76.2, 0), 1e-10);
        await Near(extrusion.EvaluateOnSurface(.25), new(228.6, -25.4, 101.6), 1e-10);

        var trim = (StepRectangularTrimmedSurface)reader.ReadSurface(228);
        await Assert.That(trim.FirstCorner.X).IsEqualTo(Math.PI / 4).Within(1e-14);
        await Assert.That(trim.SecondCorner.X).IsEqualTo(3 * Math.PI / 4).Within(1e-14);
        await Assert.That(trim.FirstCorner.Y).IsEqualTo(-.75);
        await Assert.That(trim.SecondCorner.Y).IsEqualTo(.75);
    }

    /// <summary>Keeps the full ordinary parabola when each world coordinate mixes both local gains.</summary>
    [Test]
    public async Task Should_preserve_both_parabola_gains_through_a_rotated_full_domain()
    {
        var reader = Read("""
            #200=DIRECTION('',(1.,1.,0.));
            #201=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',#200,$,#1,3.,#2);
            #202=PARABOLA('',#4,2.);
            #203=SURFACE_OF_LINEAR_EXTRUSION('',#202,#12);
            #204=SURFACE_REPLICA('',#203,#201);
            """);
        var surface = (LinearExtrusionSurface3d)reader.ReadSurface(204);
        var domain = ((Parabola3d)surface.Profile).Domain;
        await Assert.That(domain.Min).IsEqualTo(-1111.111);
        await Assert.That(domain.Max).IsEqualTo(1111.111);
        var diagonal = Math.Sqrt(.5);
        foreach (var t in new[] { domain.Min, -1d, 0d, 1d, domain.Max })
        {
            var x = 6 * t * t;
            var y = 12 * t;
            await Near(surface.Evaluate(t, .25), new(diagonal * (x - y), diagonal * (x + y), 3), 1e-8);
        }
    }

    /// <summary>Retains a hyperbola with adequate longitudinal resolution and rejects loss of its conjugate variation.</summary>
    [Test]
    public async Task Should_check_the_hyperbola_minor_variation_at_the_available_precision()
    {
        var reader = Read("""
            #200=CARTESIAN_POINT('',(0.,1048576.,0.));
            #201=CARTESIAN_POINT('',(1048576.,0.,0.));
            #202=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',$,$,#200,5.9604644775390625E-8,$);
            #203=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',$,$,#201,5.9604644775390625E-8,$);
            #204=HYPERBOLA('',#4,536870912.,0.00390625);
            #205=SURFACE_OF_REVOLUTION('',#204,#9);
            #206=SURFACE_REPLICA('',#205,#202);
            #207=SURFACE_REPLICA('',#205,#203);
            """);
        var parameter = Math.Asinh(.5);
        var expected = reader.ReadTransformation(202).Transform(reader.ReadSurface(205).Evaluate(Math.PI / 2, parameter));
        await Assert.That(expected.X).IsEqualTo(-Math.ScaleB(1, -33)).Within(1e-13);
        await Assert.That(() => reader.ReadSurface(206)).Throws<StepGeometryException>()
            .WithMessageMatching("*#206*local profile offsets*");
        var resolved = (PlacedRevolutionSurface3d)reader.ReadSurface(207);
        await Assert.That(((Hyperbola3d)resolved.Profile).SemiImaginaryAxis).IsEqualTo(Math.ScaleB(1, -32));
        await Near(resolved.Evaluate(Math.PI / 2, 0), new(1048576, 32, 0), 1e-9);
    }

    /// <summary>Checks the full parabolic interval when an interior station alone would appear safe.</summary>
    [Test]
    public async Task Should_refuse_parabolic_overflow_on_either_end_of_the_profile()
    {
        var reader = Read("""
            #200=(CONVERSION_BASED_UNIT('large length',#201)LENGTH_UNIT()NAMED_UNIT(*));
            #201=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E300),#100);
            #202=(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNIT_ASSIGNED_CONTEXT((#200))REPRESENTATION_CONTEXT('',''));
            #203=PARABOLA('',#4,1.);
            #204=SURFACE_OF_LINEAR_EXTRUSION('',#203,#12);
            #205=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',$,$,#1,1000.,$);
            #206=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',$,$,#1,0.01,$);
            #207=SURFACE_REPLICA('',#204,#205);
            #208=SURFACE_REPLICA('',#204,#206);
            """, 202);
        var parent = (LinearExtrusionSurface3d)reader.ReadSurface(204);
        var domain = ((Parabola3d)parent.Profile).Domain;
        var attempted = reader.ReadTransformation(205);
        await Assert.That(attempted.Transform(parent.Evaluate(.5, 0)).IsFinite).IsTrue();
        await Assert.That(attempted.Transform(parent.Evaluate(domain.Max, 0)).IsFinite).IsFalse();
        await Assert.That(() => reader.ReadSurface(207)).Throws<StepGeometryException>()
            .WithMessageMatching("*#207*open conic profile*finite range*");
        var resolved = (LinearExtrusionSurface3d)reader.ReadSurface(208);
        await Assert.That(((Parabola3d)resolved.Profile).Domain).IsEqualTo(domain);
        await Assert.That(resolved.Evaluate(domain.Min, 0).X / 1e298).IsEqualTo(domain.Min * domain.Min).Within(1e-8);
        await Assert.That(resolved.Evaluate(0, 0)).IsEqualTo(default(Point3d));
    }

    /// <summary>Refuses material quantization at the last floating-point quantum while preserving resolved subnormal scale.</summary>
    [Test]
    public async Task Should_keep_resolved_subnormal_open_conic_profiles()
    {
        var reader = Read("""
            #200=HYPERBOLA('',#4,4.,2.);
            #201=SURFACE_OF_LINEAR_EXTRUSION('',#200,#12);
            #202=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',$,$,#1,4.9406564584124654E-324,$);
            #203=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',$,$,#1,1.E-310,$);
            #204=SURFACE_REPLICA('',#201,#202);
            #205=SURFACE_REPLICA('',#201,#203);
            """);
        await Assert.That(() => reader.ReadSurface(204)).Throws<StepGeometryException>()
            .WithMessageMatching("*#204*open conic profile*subnormal precision*");
        var resolved = (LinearExtrusionSurface3d)reader.ReadSurface(205);
        var point = resolved.Evaluate(Math.Log(2), .5);
        await Assert.That(point.X / 1e-310).IsEqualTo(5d).Within(1e-12);
        await Assert.That(point.Y / 1e-310).IsEqualTo(1.5).Within(1e-12);
        await Assert.That(point.Z / 1e-310).IsEqualTo(2d).Within(1e-12);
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

    private static StepGeometryReader Read(string definitions, ulong? contextId = null)
    {
        var path = Path.Combine(AppContext.BaseDirectory, "Reference", "step_sweeps.stp");
        var fixture = File.ReadAllText(path);
        return new(StepPart21.Parse(fixture.Insert(fixture.LastIndexOf("ENDSEC;", StringComparison.Ordinal), definitions + "\n")), contextId);
    }
}
