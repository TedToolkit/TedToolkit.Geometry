// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts a_micro_edge_on_a_bezier_with_a_tiny_knot_span_reads_as_the_block in solidcore-step/src/topology_tests.rs.

using System.Text;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepSplineKnotClockTests
{
    private const double NarrowSpan = 1.020781457822e-7;

    /// <summary>Preserves the closed block and the STEP spline controls while resolving each modeled edge's trim interval.</summary>
    [Test]
    [Arguments(20d, 1.283e-6)]
    [Arguments(20d, 1.26e-3)]
    [Arguments(NarrowSpan, 1.283e-6)]
    [Arguments(NarrowSpan, 1.26e-3)]
    public async Task Should_resolve_a_micro_edge_on_a_cubic_Bezier(double span, double split)
    {
        var (text, microEdge, rawCurve, _, _) = MakeBox(span, split);
        var exchange = StepPart21.Parse(text);
        var reader = new StepGeometryReader(exchange);
        var raw = (BSplineCurve)reader.ReadCurve(rawCurve);
        var edge = reader.ReadEdge(microEdge);
        var spline = (BSplineCurve)edge.Curve;
        var expectedEnd = span == NarrowSpan ? Math.ScaleB(span, 28) : span;
        await Assert.That(raw.DomainEnd).IsEqualTo(span);
        await Assert.That(spline.DomainStart).IsEqualTo(0d);
        await Assert.That(spline.DomainEnd).IsEqualTo(expectedEnd);
        await Assert.That(raw.Knots.SequenceEqual(new[] { 0d, 0d, 0d, 0d, span, span, span, span })).IsTrue();
        await Assert.That(spline.ControlPoints.SequenceEqual(raw.ControlPoints)).IsTrue();
        await Assert.That(edge.Interval.Length).IsGreaterThan(1e-12);
        await Assert.That(spline.Evaluate(edge.Interval.Max).X).IsEqualTo(split).Within(1e-12);

        var result = StepGeometryReader.ReadSolids(exchange);
        await Assert.That(result.Failures.Select(failure => failure.Message).ToArray()).IsEmpty();
        var record = result.Bodies.Single().Record;
        await Assert.That((record.Faces.Length, record.Edges.Length, record.Vertices.Length)).IsEqualTo((6, 13, 9));
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.GetVolume(1e-9)).IsEqualTo(6000d).Within(6e-6);

        foreach (var imported in record.Edges)
        {
            var curve = (SplineCurveRecord)imported.Curve;
            var first = curve.Controls[0];
            var last = curve.Controls[^1];
            var length = Math.Abs(last.X - first.X) + Math.Abs(last.Y - first.Y) + Math.Abs(last.Z - first.Z);
            var end = span == NarrowSpan ? Math.ScaleB(span, length == 10 ? 27 : length == 20 ? 28 : 29) : span;
            await Assert.That(curve.Degree).IsEqualTo(3);
            await Assert.That(curve.Knots.AsSpan().SequenceEqual(new[] { 0d, 0d, 0d, 0d, end, end, end, end })).IsTrue();
            await Assert.That(imported.End - imported.Start).IsGreaterThan(1e-12);
        }
    }

    /// <summary>Aligns a bounded authored trim to the new edge interval while its raw STEP parameter range remains available.</summary>
    [Test]
    public async Task Should_keep_an_authored_pcurve_on_a_rescaled_micro_edge()
    {
        const double split = 1.283e-6;
        var (text, microEdge, _, face, pcurve) = MakeBox(NarrowSpan, split, authoredTrim: true);
        var reader = new StepGeometryReader(StepPart21.Parse(text));
        var source = reader.ReadParameterCurve(pcurve);
        var modeled = reader.ReadEdge(microEdge);
        await Assert.That((source.DomainStart, source.DomainEnd)).IsEqualTo((2d, 6d));
        await Assert.That(modeled.Interval.Length).IsGreaterThan(1e-12);

        var record = reader.ReadSplineFace(face);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var matching = record.Edges.Select((edge, index) => (edge, index)).Single(item =>
            item.edge.EndVertex is { } index && record.Vertices[index].Point.X == split);
        var trim = record.Loops.Single().Trims.Single(item => item.Edge == matching.index);
        var uv = (SplineCurve2dRecord)trim.ParameterCurve;
        await Assert.That(uv.Degree).IsEqualTo(3);
        await Assert.That((uv.Knots[0], uv.Knots[^1])).IsEqualTo((modeled.Interval.Min, modeled.Interval.Max));
        await Assert.That(uv.Controls[0].X).IsEqualTo(0d);
        await Assert.That(uv.Controls[^1].X).IsEqualTo(split);
    }

    /// <summary>Uses the local control hull of a rational spline and preserves the source controls and weights.</summary>
    [Test]
    // The first derivative term spans one knot interval and sees four controls over 30 mm.
    [Arguments(1d, 0)]
    [Arguments(1e-7, 38)]
    public async Task Should_rescale_only_the_fast_rational_parameterization(double span, int exponent)
    {
        var data = new StringBuilder();
        var points = Enumerable.Range(0, 101).Select(i =>
        {
            var id = i + 1;
            data.AppendLine($"#{id}=CARTESIAN_POINT('',({Real(10d * i)},0.,0.));");
            return $"#{id}";
        }).ToArray();
        var values = new[] { 0d }.Concat(Enumerable.Range(1, 97).Select(i => span * i / 98)).Append(span);
        var knots = string.Join(",", values.Select(Real));
        var counts = string.Join(",", new[] { 4 }.Concat(Enumerable.Repeat(1, 97)).Append(4));
        var weights = string.Join(",", Enumerable.Range(0, 101).Select(i => i % 2 == 0 ? "1." : "0.9"));
        data.AppendLine($"#110=(BOUNDED_CURVE()B_SPLINE_CURVE(3,({string.Join(",", points)}),.UNSPECIFIED.,.F.,.F.)" +
            $"B_SPLINE_CURVE_WITH_KNOTS(({counts}),({knots}),.UNSPECIFIED.)CURVE()GEOMETRIC_REPRESENTATION_ITEM()" +
            $"RATIONAL_B_SPLINE_CURVE(({weights}))REPRESENTATION_ITEM(''));");
        data.AppendLine("#111=VERTEX_POINT('',#1); #112=VERTEX_POINT('',#101); #113=EDGE_CURVE('',#111,#112,#110,.T.);");
        var reader = new StepGeometryReader(StepPart21.Parse("ISO-10303-21;DATA;\n" + data + "ENDSEC;END-ISO-10303-21;"));
        var raw = (BSplineCurve)reader.ReadCurve(110);
        var modeled = (BSplineCurve)reader.ReadEdge(113).Curve;
        await Assert.That(modeled.Knots.SequenceEqual(raw.Knots.ToArray().Select(t => Math.ScaleB(t, exponent)).ToArray())).IsTrue();
        await Assert.That(modeled.ControlPoints.SequenceEqual(raw.ControlPoints)).IsTrue();
        await Assert.That(modeled.Weights.SequenceEqual(raw.Weights)).IsTrue();

        static string Real(double value) => StepPart21Writer.FormatReal(value);
    }

    /// <summary>Reads the same ordinary rational curve under common positive weight scaling.</summary>
    [Test]
    [Arguments(0)]
    [Arguments(29)]
    public async Task Should_keep_the_ordinary_knot_clock_under_a_common_weight_scale(int exponent)
    {
        var full = Math.ScaleB(1, exponent);
        var half = Math.ScaleB(1, exponent - 1);
        var high = StepPart21Writer.FormatReal(full);
        var low = StepPart21Writer.FormatReal(half);
        var reader = new StepGeometryReader(StepPart21.Parse($$"""
            ISO-10303-21;DATA;
            #1=CARTESIAN_POINT('',(0.,0.,0.)); #2=CARTESIAN_POINT('',(1.,0.,0.));
            #3=CARTESIAN_POINT('',(2.,0.,0.)); #4=CARTESIAN_POINT('',(3.,0.,0.));
            #10=(BOUNDED_CURVE()
                B_SPLINE_CURVE(3,(#1,#2,#3,#4),.UNSPECIFIED.,.F.,.F.)
                B_SPLINE_CURVE_WITH_KNOTS((4,4),(0.,1.),.UNSPECIFIED.)
                CURVE()GEOMETRIC_REPRESENTATION_ITEM()
                RATIONAL_B_SPLINE_CURVE(({{high}},{{low}},{{high}},{{low}}))REPRESENTATION_ITEM(''));
            #11=VERTEX_POINT('',#1); #12=VERTEX_POINT('',#4); #13=EDGE_CURVE('',#11,#12,#10,.T.);
            ENDSEC;END-ISO-10303-21;
            """));
        var raw = (BSplineCurve)reader.ReadCurve(10);
        var edge = reader.ReadEdge(13);
        var modeled = (BSplineCurve)edge.Curve;
        await Assert.That(raw.Weights.SequenceEqual(new[] { full, half, full, half })).IsTrue();
        await Assert.That(modeled.Weights.SequenceEqual(raw.Weights)).IsTrue();
        await Assert.That(modeled.Knots.SequenceEqual(raw.Knots)).IsTrue();
        await Assert.That(edge.Interval).IsEqualTo(new ParameterInterval(0, 1));
        await Assert.That(modeled.Evaluate(.25).X).IsEqualTo(.66).Within(1e-14);
    }

    private static (string Text, ulong MicroEdge, ulong RawCurve, ulong SplineFace, ulong Pcurve) MakeBox(
        double span, double split, bool authoredTrim = false)
    {
        (double X, double Y, double Z)[] corners =
        [
            (0, 0, 0), (20, 0, 0), (20, 30, 0), (0, 30, 0),
            (0, 0, 10), (20, 0, 10), (20, 30, 10), (0, 30, 10),
        ];
        (int First, int Last)[] directions =
        [
            (0, 1), (1, 2), (2, 3), (3, 0), (4, 5), (5, 6),
            (6, 7), (7, 4), (0, 4), (1, 5), (2, 6), (3, 7),
        ];
        ((int Edge, bool Forward)[] Walk, (double, double, double) Origin, (double X, double Y, double Z) Normal)[] sides =
        [
            ([(3, false), (2, false), (1, false), (12, false), (0, false)], corners[0], (0, 0, -1)),
            ([(4, true), (5, true), (6, true), (7, true)], corners[4], (0, 0, 1)),
            ([(0, true), (12, true), (9, true), (4, false), (8, false)], corners[0], (0, -1, 0)),
            ([(1, true), (10, true), (5, false), (9, false)], corners[1], (1, 0, 0)),
            ([(2, true), (11, true), (6, false), (10, false)], corners[2], (0, 1, 0)),
            ([(3, true), (8, true), (7, false), (11, false)], corners[3], (-1, 0, 0)),
        ];
        var data = new StringBuilder();
        var next = 1UL;
        var vertices = corners.Select(corner => Add($"VERTEX_POINT('',#{Point(corner)})")).ToArray();
        var cut = Add($"VERTEX_POINT('',#{Point((split, 0, 0))})");
        ulong splineSupport = 0;
        ulong pcurve = 0;
        if (authoredTrim)
        {
            splineSupport = Add("B_SPLINE_SURFACE_WITH_KNOTS('',1,1," +
                $"((#{Point(corners[0])},#{Point(corners[4])}),(#{Point(corners[1])},#{Point(corners[5])}))," +
                ".UNSPECIFIED.,.F.,.F.,.F.,(2,2),(2,2),(0.,20.),(0.,10.),.UNSPECIFIED.)");
            var uvPoints = Enumerable.Range(0, 4).Select(i => Add($"CARTESIAN_POINT('',({Real(split * (i / 3d))},0.))"));
            var uv = Add($"B_SPLINE_CURVE_WITH_KNOTS('',3,({References(uvPoints)}),.UNSPECIFIED.,.F.,.F.,(4,4),(2.,6.),.UNSPECIFIED.)");
            var chart = Add("(GEOMETRIC_REPRESENTATION_CONTEXT(2)PARAMETRIC_REPRESENTATION_CONTEXT()REPRESENTATION_CONTEXT('',''))");
            var representation = Add($"DEFINITIONAL_REPRESENTATION('',(#{uv}),#{chart})");
            pcurve = Add($"PCURVE('',#{splineSupport},#{representation})");
        }

        var edges = new ulong[13];
        var rawCurve = 0UL;
        for (var i = 0; i < directions.Length; i++)
        {
            var (start, end) = directions[i];
            var (x, y, z) = corners[start];
            var (endX, endY, endZ) = corners[end];
            var points = Enumerable.Range(0, 4).Select(control =>
            {
                var t = control / 3d;
                return Point((x + t * (endX - x), y + t * (endY - y), z + t * (endZ - z)));
            });
            var curve = Add($"B_SPLINE_CURVE_WITH_KNOTS('',3,({References(points)}),.UNSPECIFIED.,.F.,.F.,(4,4),(0.,{Real(span)}),.PIECEWISE_BEZIER_KNOTS.)");
            if (i == 0)
            {
                rawCurve = curve;
                var microSupport = pcurve == 0 ? curve : Add($"SURFACE_CURVE('',#{curve},(#{pcurve}),.PCURVE_S1.)");
                edges[0] = Add($"EDGE_CURVE('',#{vertices[0]},#{cut},#{microSupport},.T.)");
                edges[12] = Add($"EDGE_CURVE('',#{cut},#{vertices[1]},#{curve},.T.)");
            }
            else
            {
                edges[i] = Add($"EDGE_CURVE('',#{vertices[start]},#{vertices[end]},#{curve},.T.)");
            }
        }

        var faces = new ulong[sides.Length];
        for (var i = 0; i < sides.Length; i++)
        {
            var (walk, origin, normal) = sides[i];
            var uses = walk.Select(use => Add($"ORIENTED_EDGE('',*,*,#{edges[use.Edge]},{(use.Forward ? ".T." : ".F.")})"));
            var loop = Add($"EDGE_LOOP('',({References(uses)}))");
            var bound = Add($"FACE_OUTER_BOUND('',#{loop},.T.)");
            ulong support;
            if (i == 2 && splineSupport != 0)
            {
                support = splineSupport;
            }
            else
            {
                var x = normal.X == 0 ? (1d, 0d, 0d) : (0d, 1d, 0d);
                var placement = Add($"AXIS2_PLACEMENT_3D('',#{Point(origin)},#{Direction(normal)},#{Direction(x)})");
                support = Add($"PLANE('',#{placement})");
            }
            faces[i] = Add($"ADVANCED_FACE('',(#{bound}),#{support},.T.)");
        }

        var shell = Add($"CLOSED_SHELL('',({References(faces)}))");
        var solid = Add($"MANIFOLD_SOLID_BREP('block',#{shell})");
        var length = Add("(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.))");
        var angle = Add("(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.RADIAN.))");
        var solidAngle = Add("(NAMED_UNIT(*)SI_UNIT($,.STERADIAN.)SOLID_ANGLE_UNIT())");
        var accuracy = Add($"UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-6),#{length},'distance_accuracy_value','')");
        var context = Add($"(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#{accuracy}))GLOBAL_UNIT_ASSIGNED_CONTEXT((#{length},#{angle},#{solidAngle}))REPRESENTATION_CONTEXT('',''))");
        Add($"ADVANCED_BREP_SHAPE_REPRESENTATION('',(#{solid}),#{context})");
        return ("ISO-10303-21;\nHEADER;FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));ENDSEC;\nDATA;\n" + data +
            "ENDSEC;\nEND-ISO-10303-21;\n", edges[0], rawCurve, faces[2], pcurve);

        ulong Add(string entity)
        {
            var id = next++;
            data.Append('#').Append(id).Append('=').Append(entity).Append(";\n");
            return id;
        }

        ulong Point((double X, double Y, double Z) point) =>
            Add($"CARTESIAN_POINT('',({Real(point.X)},{Real(point.Y)},{Real(point.Z)}))");
        ulong Direction((double X, double Y, double Z) direction) =>
            Add($"DIRECTION('',({Real(direction.X)},{Real(direction.Y)},{Real(direction.Z)}))");
        static string References(IEnumerable<ulong> ids) => string.Join(",", ids.Select(id => $"#{id}"));
        static string Real(double value) => StepPart21Writer.FormatReal(value);
    }
}
