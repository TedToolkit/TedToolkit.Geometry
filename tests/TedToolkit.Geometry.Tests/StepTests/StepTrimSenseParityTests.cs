// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-step/src/topology_tests.rs::issue_33643_rectangular_trimmed_surface_honours_senses.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Record.Step;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepTrimSenseParityTests
{
    [Test]
    [Arguments(true, true)]
    [Arguments(false, true)]
    [Arguments(true, false)]
    [Arguments(false, false)]
    public async Task Should_keep_the_basis_clock_and_offset_along_the_oriented_normal(bool us, bool vs)
    {
        var reader = new StepGeometryReader(Exchange($"""
            #7=PLANE('',#4);
            #8=RECTANGULAR_TRIMMED_SURFACE('',#7,0.,10.,0.,10.,{Flag(us)},{Flag(vs)});
            #9=DIRECTION('',(0.,0.,-1.));
            #10=CIRCLE('',#4,5.);
            #11=VECTOR('',#9,3.);
            #12=SURFACE_OF_LINEAR_EXTRUSION('',#10,#11);
            #13=RECTANGULAR_TRIMMED_SURFACE('',#12,0.,6.283185307179586,0.,3.,{Flag(us)},{Flag(vs)});
            #14=OFFSET_SURFACE('',#13,1.,.F.);
            #15=RECTANGULAR_TRIMMED_SURFACE('',#6,0.,6.283185307179586,0.,10.,{Flag(us)},{Flag(vs)});
            #16=OFFSET_SURFACE('',#15,1.,.F.);
            """));
        var flip = us != vs;
        var plane = (StepRectangularTrimmedSurface)reader.ReadSurface(8);
        var jet = plane.EvaluateWithDerivatives(1, 9);
        await Assert.That(jet.Point).IsEqualTo(new Point3d(1, 9, 0));
        await Assert.That(jet.DerivativeU).IsEqualTo(new Vector3d(1, 0, 0));
        await Assert.That(jet.DerivativeV).IsEqualTo(new Vector3d(0, 1, 0));
        await Assert.That(plane.EvaluateNormal(5, 5).Z).IsEqualTo(flip ? -1d : 1d).Within(1e-9);

        var cylinder = (StepRectangularTrimmedSurface)reader.ReadSurface(15);
        await Assert.That(cylinder.Evaluate(.2, 6)).IsEqualTo(cylinder.Basis.Evaluate(.2, 6));
        await Assert.That(cylinder.EvaluateNormal(0, 6).X).IsEqualTo(flip ? -1d : 1d).Within(1e-9);
        await CheckRadius(reader.ReadSurface(16), .2, 6, flip ? 4 : 6);
        // The -Z extrusion already has an inward natural normal. V is the
        // multiplier of the three-unit extrusion vector, not an axial height.
        var extrusion = (StepRectangularTrimmedSurface)reader.ReadSurface(13);
        await Assert.That(extrusion.Evaluate(.2, 2).Z).IsEqualTo(-6d).Within(1e-12);
        await CheckRadius(reader.ReadSurface(14), .2, 2, flip ? 6 : 4);
    }

    [Test]
    public async Task Should_compose_nested_senses_through_offsets_and_round_trip_the_authored_distances()
    {
        var reader = new StepGeometryReader(Exchange("""
            #10=RECTANGULAR_TRIMMED_SURFACE('',#6,0.,6.283185307179586,0.,10.,.F.,.T.);
            #11=RECTANGULAR_TRIMMED_SURFACE('',#10,0.,6.283185307179586,0.,10.,.T.,.F.);
            #12=OFFSET_SURFACE('',#11,1.,.F.);
            #13=OFFSET_SURFACE('',#10,1.,.F.);
            #14=OFFSET_SURFACE('',#13,0.5,.U.);
            #15=RECTANGULAR_TRIMMED_SURFACE('',#13,0.,6.283185307179586,0.,10.,.T.,.F.);
            #16=OFFSET_SURFACE('',#15,0.5,.F.);
            """));
        await CheckRadius(reader.ReadSurface(12), .2, 6, 6);
        await CheckRadius(reader.ReadSurface(16), .2, 6, 4.5);
        var outer = (StepRectangularTrimmedSurface)reader.ReadSurface(15);
        await Assert.That(outer.EvaluateNormal(0, 6).X).IsEqualTo(1d).Within(1e-9);

        var nested = (StepOffsetSurface)reader.ReadSurface(14);
        await CheckRadius(nested, .2, 6, 3.5);
        var entities = new StepPart21Writer();
        var id = new StepGeometryWriter(entities).AddSurface(nested);
        var restored = (StepOffsetSurface)new StepGeometryReader(StepPart21.Parse(
            entities.WriteFile("offset.stp", "AUTOMOTIVE_DESIGN"))).ReadSurface(id);
        await Assert.That(restored.Distance).IsEqualTo(.5);
        var first = (StepOffsetSurface)restored.Basis;
        await Assert.That(first.Distance).IsEqualTo(1d);
        var rectangle = (StepRectangularTrimmedSurface)first.Basis;
        await Assert.That((rectangle.USense, rectangle.VSense)).IsEqualTo((false, true));
        await CheckRadius(restored, .2, 6, 3.5);
    }

    [Test]
    public async Task Should_refuse_an_unknown_trim_sense_and_an_unresolved_normal()
    {
        var reader = new StepGeometryReader(Exchange("""
            #7=PLANE('',#4);
            #8=RECTANGULAR_TRIMMED_SURFACE('',#7,0.,10.,0.,10.,.U.,.T.);
            #9=RECTANGULAR_TRIMMED_SURFACE('',#7,0.,10.,0.,10.,.F.,.T.);
            """));
        await Assert.That(() => reader.ReadSurface(8)).Throws<StepGeometryException>();
        var trim = (StepRectangularTrimmedSurface)reader.ReadSurface(9);
        // The pin probes u±1e-6. At this magnitude both stations round to u.
        await Assert.That(() => trim.EvaluateNormal(1e20, 1)).Throws<ArithmeticException>();
    }

    [Test]
    [Arguments(true, true)]
    [Arguments(false, true)]
    [Arguments(true, false)]
    [Arguments(false, false)]
    public async Task Should_preserve_both_open_band_sides_without_a_face_repair(bool us, bool vs)
    {
        foreach (var outward in new[] { true, false })
        {
            var result = StepGeometryReader.ReadSolids(Cylinder(us, vs, outward, closed: false));
            await Assert.That(result.Failures.IsEmpty).IsTrue().Because(string.Join(" | ", result.Failures.Select(f => f.Message)));
            var sheet = result.Bodies.Single();
            await Assert.That(sheet.Notes.Any(n => n.Contains("turned over", StringComparison.Ordinal))).IsFalse();
            await Assert.That(sheet.Record.Regions.Length).IsEqualTo(1);
            var use = sheet.Record.Shells.Single().Faces.Single();
            var reversed = use.IsReversed ^ sheet.Record.Regions.Single().Shells.Single().IsReversed;
            var body = BrepConverter.ToKernel(sheet.Record, validateTopology: true);
            var surface = body.GetFace(new(use.Face)).NurbsForm;
            await Assert.That(surface.TryDropPoint(new(5, 0, 5), out var sample)).IsTrue();
            await Assert.That(sample.Distance).IsLessThan(1e-8);
            var (_, du, dv) = surface.EvaluateWithDerivatives(sample.Parameters.X, sample.Parameters.Y);
            var normal = du.Cross(dv);
            var scale = (reversed ? -1d : 1d) / normal.Length;
            await Assert.That(normal.X * scale).IsEqualTo(outward ? 1d : -1d).Within(1e-9);
            await Assert.That(Math.Abs(normal.Y * scale) + Math.Abs(normal.Z * scale)).IsLessThan(2e-9);
        }
    }


    [Test]
    public async Task Should_map_the_offset_of_a_flipped_cylinder_to_the_inward_radius_before_orienting_its_band()
    {
        var result = StepGeometryReader.ReadSolids(Cylinder(us: false, vs: true, outward: true, closed: false, offset: true));
        await Assert.That(result.Failures.IsEmpty).IsTrue().Because(string.Join(" | ", result.Failures.Select(f => f.Message)));
        var sheet = result.Bodies.Single();
        await Assert.That(sheet.Notes.Any(n => n.Contains("turned over", StringComparison.Ordinal))).IsFalse();
        await Assert.That(sheet.Record.Regions.Length).IsEqualTo(1);
        var carrier = (CylinderSurfaceRecord)sheet.Record.Faces.Single().SurfaceLabel!;
        await Assert.That(carrier.Radius).IsEqualTo(4d).Within(1e-12);
        var face = sheet.Record.Shells.Single().Faces.Single();
        await Assert.That(face.IsReversed ^ sheet.Record.Regions.Single().Shells.Single().IsReversed).IsFalse();
    }

    [Test]
    public async Task Should_close_the_reversed_trimmed_side_without_repairing_a_cylinder_cap()
    {
        var result = StepGeometryReader.ReadSolids(Cylinder(us: false, vs: true, outward: true, closed: true));
        await Assert.That(result.Failures.IsEmpty).IsTrue().Because(string.Join(" | ", result.Failures.Select(f => f.Message)));
        var solid = result.Bodies.Single();
        await Assert.That(solid.Notes.IsEmpty).IsTrue().Because(string.Join(" | ", solid.Notes));
        var body = BrepConverter.ToKernel(solid.Record, validateTopology: true);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        var expected = 250 * Math.PI;
        await Assert.That(body.GetVolume(relativeTolerance: 1e-7)).IsEqualTo(expected).Within(1e-6 * expected);
    }

    private static async Task CheckRadius(ISurface3d surface, double u, double v, double radius)
    {
        var p = surface.Evaluate(u, v);
        await Assert.That(double.Hypot(p.X, p.Y)).IsEqualTo(radius).Within(1e-12);
        await Assert.That(p.X).IsEqualTo(radius * Math.Cos(u)).Within(1e-12);
        await Assert.That(p.Y).IsEqualTo(radius * Math.Sin(u)).Within(1e-12);
    }

    private static string Flag(bool value) => value ? ".T." : ".F.";

    private static StepExchange Cylinder(bool us, bool vs, bool outward, bool closed, bool offset = false)
    {
        var faceSense = Flag(outward != (us != vs));
        var radius = offset ? "4." : "5.";
        var carrier = offset ? "#11=OFFSET_SURFACE('',#10,1.,.F.);" : "";
        var support = offset ? "#11" : "#10";
        var shell = closed
            ? """
                #34=EDGE_LOOP('',(#30,#38,#31,#39));
                #35=FACE_OUTER_BOUND('',#34,.T.);
                #36=ADVANCED_FACE('',(#35),#10,.F.);
                #16=VECTOR('',#2,1.);
                #26=EDGE_CURVE('',#20,#21,#37,.T.);
                #37=LINE('',#17,#16);
                #38=ORIENTED_EDGE('',*,*,#26,.T.);
                #39=ORIENTED_EDGE('',*,*,#26,.F.);
                #40=ORIENTED_EDGE('',*,*,#24,.F.);
                #41=EDGE_LOOP('',(#40));
                #42=FACE_OUTER_BOUND('',#41,.T.);
                #43=PLANE('',#4);
                #44=ADVANCED_FACE('',(#42),#43,.F.);
                #45=ORIENTED_EDGE('',*,*,#25,.T.);
                #46=EDGE_LOOP('',(#45));
                #47=FACE_OUTER_BOUND('',#46,.T.);
                #48=PLANE('',#8);
                #49=ADVANCED_FACE('',(#47),#48,.T.);
                #50=CLOSED_SHELL('',(#44,#36,#49));
                #51=MANIFOLD_SOLID_BREP('trimmed cylinder',#50);
                """
            : $"""
                #32=EDGE_LOOP('',(#30));
                #33=EDGE_LOOP('',(#31));
                #34=FACE_OUTER_BOUND('',#32,.T.);
                #35=FACE_BOUND('',#33,.T.);
                #36=ADVANCED_FACE('',(#34,#35),{support},{faceSense});
                #50=OPEN_SHELL('',(#36));
                #51=SHELL_BASED_SURFACE_MODEL('band',(#50));
                """;
        return Exchange($"""
            #7=CARTESIAN_POINT('',(0.,0.,10.));
            #8=AXIS2_PLACEMENT_3D('',#7,#2,#3);
            #10=RECTANGULAR_TRIMMED_SURFACE('',#6,0.,6.283185307179586,0.,10.,{Flag(us)},{Flag(vs)});
            {carrier}
            #17=CARTESIAN_POINT('',({radius},0.,0.));
            #18=CARTESIAN_POINT('',({radius},0.,10.));
            #20=VERTEX_POINT('',#17);
            #21=VERTEX_POINT('',#18);
            #22=CIRCLE('',#4,{radius});
            #23=CIRCLE('',#8,{radius});
            #24=EDGE_CURVE('',#20,#20,#22,.T.);
            #25=EDGE_CURVE('',#21,#21,#23,.T.);
            #30=ORIENTED_EDGE('',*,*,#24,{Flag(outward)});
            #31=ORIENTED_EDGE('',*,*,#25,{Flag(!outward)});
            {shell}
            """);
    }

    private static StepExchange Exchange(string entities) => StepPart21.Parse($"""
        ISO-10303-21;
        HEADER;FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));ENDSEC;
        DATA;
        #1=CARTESIAN_POINT('',(0.,0.,0.));
        #2=DIRECTION('',(0.,0.,1.));
        #3=DIRECTION('',(1.,0.,0.));
        #4=AXIS2_PLACEMENT_3D('',#1,#2,#3);
        #6=CYLINDRICAL_SURFACE('',#4,5.);
        {entities}
        ENDSEC;
        END-ISO-10303-21;
        """);
}
