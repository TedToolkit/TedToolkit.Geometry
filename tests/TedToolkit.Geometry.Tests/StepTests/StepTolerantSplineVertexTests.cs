// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-step/src/topology_tests.rs::a_strip_whose_end_is_one_vertex_within_its_tolerance_reads.

using System.Text;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepTolerantSplineVertexTests
{
    private const double StatedTolerance = .01;

    /// <summary>Keeps the exact authored trims and existing reach for a strip whose end is inside its vertex ball.</summary>
    [Test]
    [Arguments(0d, false)]
    [Arguments(0d, true)]
    [Arguments(.03d, true)]
    public async Task Should_keep_an_authored_strip_whose_natural_side_fits_its_vertex(double bow, bool sharedEnd)
    {
        var result = StepGeometryReader.ReadSolids(StepPart21.Parse(Strip(bow, sharedEnd)));
        await Assert.That(result.Failures.Select(failure => failure.Message).ToArray()).IsEmpty();
        var imported = result.Bodies.Single();
        var record = imported.Record;
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var expected = sharedEnd ? 3 : 4;
        await Assert.That(record.Faces.Length).IsEqualTo(1);
        await Assert.That(record.Edges.Length).IsEqualTo(expected);
        await Assert.That(record.Vertices.Length).IsEqualTo(expected);
        await Assert.That(record.Shells.Length).IsEqualTo(1);
        await Assert.That(record.Regions.Single().IsExterior).IsTrue();
        await Assert.That(imported.ToleranceMillimeters).IsEqualTo(StatedTolerance).Within(1e-14);
        await Assert.That(record.Vertices.Max(vertex => vertex.Tolerance)).IsEqualTo(sharedEnd ? .0225 : StatedTolerance).Within(1e-13);
        var support = record.Faces.Single().Surface;
        await Assert.That(support).IsNotNull();
        await Assert.That(support!.Controls.Max(point => point.Z)).IsEqualTo(bow);
        var trims = record.Loops.Single().Trims;
        await Assert.That(trims.Length).IsEqualTo(expected);
        await Assert.That(trims.All(trim => trim.Edge.HasValue && trim.ParameterCurve is SplineCurve2dRecord { Degree: 1 })).IsTrue();
        var positions = trims.Select(trim =>
        {
            var controls = ((SplineCurve2dRecord)trim.ParameterCurve).Controls;
            return trim.IsReversed ? (Start: controls[^1], End: controls[0]) : (Start: controls[0], End: controls[^1]);
        }).ToArray();
        var gaps = positions.Select((use, i) => double.Hypot(use.End.X - positions[(i + 1) % expected].Start.X,
            use.End.Y - positions[(i + 1) % expected].Start.Y)).Order().ToArray();
        await Assert.That(gaps.Take(expected - 1).All(gap => gap == 0)).IsTrue();
        await Assert.That(gaps[^1]).IsEqualTo(sharedEnd ? 1 : 0);
    }

    /// <summary>Refuses a far side that leaves its shared vertex ball between exact edge endpoints.</summary>
    [Test]
    [Arguments(.05d)]
    [Arguments(5d)]
    public async Task Should_refuse_an_authored_spline_side_that_exceeds_its_shared_vertex_reach(double bow)
    {
        var result = StepGeometryReader.ReadSolids(StepPart21.Parse(Strip(bow, sharedEnd: true)));
        await Assert.That(result.Bodies.IsEmpty).IsTrue();
        await Assert.That(result.Failures.Single().Message).Contains("neither closes nor collapses to a point within the vertex tolerance");
    }

    private static string Strip(double bow, bool sharedEnd)
    {
        var data = new StringBuilder();
        var next = 1UL;
        var a0 = Point(0, 0, 0);
        var a0v = Vertex(a0);
        var b0 = Point(0, .03, 0);
        var b0v = Vertex(b0);
        var a1 = Point(10, 0, 0);
        var b1 = Point(10, .03, 0);
        var a1v = Vertex(sharedEnd ? Point(10, .015, 0) : a1);
        var b1v = sharedEnd ? a1v : Vertex(b1);
        var m0 = Point(0, .015, 0);
        var m1 = Point(10, .015, bow);
        var patch = Add($"B_SPLINE_SURFACE_WITH_KNOTS('',1,2,((#{a0},#{m0},#{b0}),(#{a1},#{m1},#{b1})),.UNSPECIFIED.,.F.,.F.,.F.,(2,2),(3,3),(0.,1.),(0.,1.),.UNSPECIFIED.)");
        var uvContext = Add("(GEOMETRIC_REPRESENTATION_CONTEXT(2)REPRESENTATION_CONTEXT('',''))");

        // The pinned test's injected Strip provider returns exactly these same degree-one
        // charts, stored here as public STEP PCURVE entities on this authored support.
        var sideA = Edge(a0v, a1v, a0, (1, 0, 0), 1, (0, 0), (1, 0));
        var sideB = Edge(b0v, b1v, b0, (1, 0, 0), 1, (0, 1), (1, 1));
        var across = Edge(a0v, b0v, a0, (0, 1, 0), .03, (0, 0), (0, 1));
        var alongB = Use(sideB, true);
        var backA = Use(sideA, false);
        var acrossStart = Use(across, true);
        var uses = sharedEnd ? $"#{alongB},#{backA},#{acrossStart}" :
            $"#{alongB},#{Use(Edge(b1v, a1v, b1, (0, -1, 0), .03, (1, 1), (1, 0)), true)},#{backA},#{acrossStart}";
        var loop = Add($"EDGE_LOOP('',({uses}))");
        var bound = Add($"FACE_OUTER_BOUND('',#{loop},.T.)");
        var face = Add($"ADVANCED_FACE('',(#{bound}),#{patch},.F.)");
        var shell = Add($"OPEN_SHELL('',(#{face}))");
        var model = Add($"SHELL_BASED_SURFACE_MODEL('strip',(#{shell}))");
        var length = Add("(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.))");
        var angle = Add("(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.RADIAN.))");
        var solidAngle = Add("(NAMED_UNIT(*)SI_UNIT($,.STERADIAN.)SOLID_ANGLE_UNIT())");
        var accuracy = Add($"UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE({Real(StatedTolerance)}),#{length},'distance_accuracy_value','')");
        var context = Add($"(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#{accuracy}))GLOBAL_UNIT_ASSIGNED_CONTEXT((#{length},#{angle},#{solidAngle}))REPRESENTATION_CONTEXT('',''))");
        Add($"ADVANCED_BREP_SHAPE_REPRESENTATION('',(#{model}),#{context})");
        return "ISO-10303-21;\nHEADER;FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));ENDSEC;\nDATA;\n" +
            data + "ENDSEC;\nEND-ISO-10303-21;\n";

        ulong Add(string entity)
        {
            var id = next++;
            data.Append('#').Append(id).Append('=').Append(entity).Append(";\n");
            return id;
        }

        ulong Point(double x, double y, double z) => Add($"CARTESIAN_POINT('',({Real(x)},{Real(y)},{Real(z)}))");
        ulong Vertex(ulong point) => Add($"VERTEX_POINT('',#{point})");
        ulong Use(ulong edge, bool along) => Add($"ORIENTED_EDGE('',*,*,#{edge},{(along ? ".T." : ".F.")})");

        ulong Edge(ulong start, ulong end, ulong origin, (double X, double Y, double Z) direction, double magnitude,
            (double U, double V) first, (double U, double V) last)
        {
            var axis = Add($"DIRECTION('',({Real(direction.X)},{Real(direction.Y)},{Real(direction.Z)}))");
            var vector = Add($"VECTOR('',#{axis},{Real(magnitude)})");
            var line = Add($"LINE('',#{origin},#{vector})");
            var uv0 = Add($"CARTESIAN_POINT('',({Real(first.U)},{Real(first.V)}))");
            var uv1 = Add($"CARTESIAN_POINT('',({Real(last.U)},{Real(last.V)}))");
            var guide = Add($"B_SPLINE_CURVE_WITH_KNOTS('',1,(#{uv0},#{uv1}),.UNSPECIFIED.,.F.,.F.,(2,2),(0.,1.),.UNSPECIFIED.)");
            var definition = Add($"DEFINITIONAL_REPRESENTATION('',(#{guide}),#{uvContext})");
            var pcurve = Add($"PCURVE('',#{patch},#{definition})");
            var surfaceCurve = Add($"SURFACE_CURVE('',#{line},(#{pcurve}),.CURVE_3D.)");
            return Add($"EDGE_CURVE('',#{start},#{end},#{surfaceCurve},.T.)");
        }

        static string Real(double value) => StepPart21Writer.FormatReal(value);
    }
}
