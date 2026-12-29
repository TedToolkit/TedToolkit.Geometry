// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-step/src/geom_tests.rs and topology_tests.rs for #33823.
// The CADIR reader applies Assembly::cones_as_stored in solidcore-cadir/src/lib.rs.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.CadIr;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepNearCylinderParityTests
{
    [Test]
    [Arguments(0d)]
    [Arguments(3.49e-14)]
    [Arguments(-3.49e-14)]
    public async Task Should_keep_the_raw_half_angle_and_normal_until_the_face_is_known(double angle)
    {
        var exchange = Band(angle);
        var reader = new StepGeometryReader(exchange);
        var support = (ConeSurface3d)reader.ReadAnalyticSurface(8);
        await Assert.That(support.HalfAngleRadians).IsEqualTo(angle);
        var (point, du, dv) = support.EvaluateWithDerivatives(0, 7);
        await Assert.That(point.X).IsEqualTo(5 + 7 * Math.Tan(angle)).Within(1e-14);
        await Assert.That(point.Z).IsEqualTo(7d);
        await Assert.That(du.Cross(dv).X).IsGreaterThan(0d);
        await Assert.That(((ConeSurface3d)reader.ReadSurface(9)).HalfAngleRadians).IsEqualTo(angle);
        await Assert.That(() => new ConeSurface3d(default, 5, angle)).Throws<ArgumentOutOfRangeException>();

        var record = reader.ReadShell(104);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(record.Faces.Single().SurfaceLabel).IsTypeOf<CylinderSurfaceRecord>();
        var cylinder = (CylinderSurfaceRecord)record.Faces.Single().SurfaceLabel!;
        await Assert.That(cylinder.Radius).IsEqualTo(5d);
        await Assert.That(cylinder.Frame.Origin).IsEqualTo(new Coordinate3(0, 0, 0));
        await Assert.That(record.Faces[0].FirstSideIsReversed).IsFalse();
    }

    [Test]
    [Arguments(-1d, .5)]
    [Arguments(1d, 2d)]
    [Arguments(1d, -2d)]
    [Arguments(1d, Math.PI / 2)]
    [Arguments(1d, Math.PI / 2 - 1e-12)]
    public async Task Should_refuse_an_invalid_radius_or_angle_before_fitting(double radius, double angle)
    {
        var reader = new StepGeometryReader(Band(angle, radius));
        await Assert.That(() => reader.ReadAnalyticSurface(8)).Throws<StepGeometryException>();
    }

    [Test]
    public async Task Should_keep_the_closed_tube_despite_a_rounding_error()
    {
        var source = File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "Reference", "step_bands.stp"));
        var exchange = StepPart21.Parse(source.Replace("CYLINDRICAL_SURFACE('',#5,5.);",
            "CONICAL_SURFACE('',#5,5.,-3.49E-14);", StringComparison.Ordinal));
        var record = new StepGeometryReader(exchange).ReadSolid(101);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(record.Faces.Count(face => face.SurfaceLabel is CylinderSurfaceRecord)).IsEqualTo(2);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.GetVolume(1e-7)).IsEqualTo(64 * Math.PI).Within(1e-5);
    }

    [Test]
    [Arguments(.5e-4, true)]
    [Arguments(2e-4, false)]
    [Arguments(.3, false)]
    public async Task Should_limit_radial_deviation_over_the_whole_wall(double angle, bool cylindrical)
    {
        var body = new StepGeometryReader(Band(angle)).ReadShell(104);
        await Assert.That(body.Faces.Single().SurfaceLabel is CylinderSurfaceRecord).IsEqualTo(cylindrical);
        if (!cylindrical)
            await Assert.That(((ConeSurfaceRecord)body.Faces.Single().SurfaceLabel!).HalfAngleRadians).IsEqualTo(angle);
    }

    [Test]
    public async Task Should_test_the_composed_offset_radius_only_once()
    {
        var angle = Math.Atan(.01);
        var outer = 1 + 100 / Math.Cos(angle);
        var body = new StepGeometryReader(Band(angle, 1, height: .01, composedRadius: outer)).ReadShell(104);
        var cylinder = (CylinderSurfaceRecord)body.Faces.Single().SurfaceLabel!;
        await Assert.That(cylinder.Radius).IsEqualTo(outer).Within(1e-12);
        await Assert.That(Math.Abs(cylinder.Radius - 101)).IsGreaterThan(.001);
    }

    [Test]
    public async Task Should_keep_a_cone_whose_only_edge_winds_around_the_apex()
    {
        var source = File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "Reference", "step_poles.stp"))
            .Replace("5.,0.4636476090008061);", "5.,0.0001);", StringComparison.Ordinal)
            .Replace("#52=ADVANCED_FACE('',(#46,#51),#47,.T.);", "#52=ADVANCED_FACE('',(#46),#47,.T.);", StringComparison.Ordinal);
        var solid = new StepGeometryReader(StepPart21.Parse(source)).ReadSolid(57);
        var cone = (ConeSurfaceRecord)solid.Faces.Single(face => face.SurfaceLabel is ConeSurfaceRecord).SurfaceLabel!;
        await Assert.That(cone.HalfAngleRadians).IsEqualTo(.0001d);
    }

    [Test]
    public async Task Should_preserve_a_stored_CADIR_cone_even_when_the_tolerance_exceeds_the_taper()
    {
        // Assembly::cones_as_stored. The same 0.002 mm taper is below this
        // document's 0.005 mm uncertainty. The two rims carry a stored cone.
        const double angle = 2e-4;
        const double radius = 5, height = 10;
        var upper = radius + height * Math.Tan(angle);
        var axis = new { x = 0, y = 0, z = 1 };
        var reference = new { x = 1, y = 0, z = 0 };
        var bytes = System.Text.Json.JsonSerializer.SerializeToUtf8Bytes(new
        {
            ir_version = "10",
            decode_depth = "geometry",
            units = new { length = "millimeter" },
            tolerances = new { linear = .005, angular = 1e-10 },
            model = new
            {
                bodies = new[] { new { id = "taper", kind = "sheet", regions = new[] { "material" } } },
                regions = new[] { new { id = "material", body = "taper", shells = new[] { "wall" } } },
                shells = new[] { new { id = "wall", region = "material", members = new[] { new { kind = "face", id = "band" } } } },
                surfaces = new[] { new { id = "support", geometry = new
                {
                    kind = "cone", origin = new { x = 0, y = 0, z = 0 }, axis, ref_direction = reference,
                    radius, ratio = 1, half_angle = angle,
                } } },
                faces = new[] { new { id = "band", shell = "wall", surface = "support", sense = "forward",
                    loops = new { classification = "unspecified", loops = new[] { "high", "low" } } } },
                loops = new[] { RimLoop("low"), RimLoop("high") },
                coedges = new[] { Use("low", "forward"), Use("high", "reversed") },
                edges = new[] { Rim("low"), Rim("high") },
                curves = new[] { Carrier("low", radius, 0), Carrier("high", upper, height) },
                vertices = new[] { new { id = "low-v", point = "low-p" }, new { id = "high-v", point = "high-p" } },
                points = new[] { new { id = "low-p", position = new { x = radius, y = 0, z = 0d } },
                    new { id = "high-p", position = new { x = upper, y = 0, z = height } } },
                subds = Array.Empty<object>(),
            },
            native = new { },
        });
        var imported = CadIrGeometryReader.ReadBodies(bytes);
        await Assert.That(imported.Failures.IsEmpty).IsTrue().Because(string.Join(" | ", imported.Failures.Select(f => f.Message)));
        var record = imported.Regions.Single().Record;
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var face = record.Faces.Single();
        var stored = (ConeSurfaceRecord)face.SurfaceLabel!;
        await Assert.That(stored.HalfAngleRadians).IsEqualTo(angle);
        await Assert.That(stored.RadiusAtOrigin).IsEqualTo(radius);
        var domain = face.ModeledDomain!.Value;
        await Assert.That(domain.VEnd - domain.VStart).IsEqualTo(height).Within(1e-12);

        static object RimLoop(string id) => new { id, face = "band", boundary = new { kind = "ring", coedges = new[] { id + "-use" } } };
        static object Use(string rim, string sense) => new
        {
            id = rim + "-use", owner_loop = rim, edge = rim + "-edge", radial_next = rim + "-use", sense,
        };
        static object Rim(string rim) => new
        {
            id = rim + "-edge", start = rim + "-v", end = rim + "-v",
            carrier = new { curve = rim + "-curve", param_range = new[] { 0d, Math.Tau } },
        };
        object Carrier(string rim, double r, double z) => new
        {
            id = rim + "-curve",
            geometry = new { kind = "circle", center = new { x = 0, y = 0, z }, axis, ref_direction = reference, radius = r },
        };
    }

    // Use the same 5 mm reference radius and the 10 mm high uncertainty
    // witness as topology_tests.rs. The upper rim is authored on the cone.
    private static StepExchange Band(double angle, double radius = 5, double height = 10, double? composedRadius = null)
    {
        var baseRadius = composedRadius ?? radius;
        var upper = baseRadius + height * Math.Tan(angle);
        var support = composedRadius.HasValue
            ? "#200=OFFSET_SURFACE('',#8,40.,.F.);#9=OFFSET_SURFACE('',#200,60.,.F.);"
            : "#9=SURFACE_REPLICA('',#8,#10);";
        return StepPart21.Parse(FormattableString.Invariant($"""
            ISO-10303-21;
            HEADER;FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));ENDSEC;
            DATA;
            #1=CARTESIAN_POINT('',(0.,0.,0.));
            #2=CARTESIAN_POINT('',(0.,0.,{height:R}));
            #3=DIRECTION('',(0.,0.,1.));
            #4=DIRECTION('',(1.,0.,0.));
            #5=AXIS2_PLACEMENT_3D('',#1,#3,#4);
            #6=AXIS2_PLACEMENT_3D('',#2,#3,#4);
            #7=DIRECTION('',(0.,1.,0.));
            #8=CONICAL_SURFACE('',#5,{radius:R},{angle:R});
            #10=CARTESIAN_TRANSFORMATION_OPERATOR_3D('',#4,#7,#1,1.,#3);
            {support}
            #20=CARTESIAN_POINT('',({baseRadius:R},0.,0.));
            #21=VERTEX_POINT('',#20);
            #24=CIRCLE('',#5,{baseRadius:R});
            #25=EDGE_CURVE('',#21,#21,#24,.T.);
            #30=CARTESIAN_POINT('',({upper:R},0.,{height:R}));
            #31=VERTEX_POINT('',#30);
            #34=CIRCLE('',#6,{upper:R});
            #35=EDGE_CURVE('',#31,#31,#34,.T.);
            #60=ORIENTED_EDGE('',*,*,#25,.T.);
            #61=EDGE_LOOP('',(#60));
            #62=FACE_OUTER_BOUND('',#61,.T.);
            #63=ORIENTED_EDGE('',*,*,#35,.F.);
            #64=EDGE_LOOP('',(#63));
            #65=FACE_BOUND('',#64,.T.);
            #66=ADVANCED_FACE('',(#62,#65),#9,.T.);
            #104=OPEN_SHELL('',(#66));
            ENDSEC;
            END-ISO-10303-21;
            """));
    }
}
