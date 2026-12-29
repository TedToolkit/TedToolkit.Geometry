// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-step/src/topology_tests.rs::{patch_sheet,a_boundary_gap_is_covered_only_where_the_face_is_the_whole_patch}.

using System.Text;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepWholeBilinearBoundaryTests
{
    private const double StatedTolerance = 1e-5;
    private const double Offset = 2e-5;

    /// <summary>Recovers all four natural-side trims without changing the support or the file tolerance.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_cover_the_four_affine_edges_of_the_whole_bilinear_patch(bool reversedLines)
    {
        var exchange = PatchSheet(Offset, "whole", reversedLines);
        var result = StepGeometryReader.ReadSolids(exchange);
        await Assert.That(result.Failures.IsEmpty).IsTrue().Because(string.Join(" | ", result.Failures.Select(failure => failure.Message)));
        var read = result.Bodies.Single();
        // assembly.rs::measure_boundary_edges names all four edges before any pcurve proof.
        await Assert.That(read.Notes.Single(n => n.Contains("edges lie off", StringComparison.Ordinal))).IsEqualTo(
            "4 edges lie off their faces' surfaces by more than 0.00001 mm: their tolerances are the gaps they have (up to 6.000e-5 mm)");
        var context = StepRepresentationContext.Read(exchange, read.RepresentationContextId!.Value);
        await Assert.That(context.DistanceUncertaintyMillimeters!.Value).IsEqualTo(StatedTolerance).Within(1e-14);
        await Assert.That(read.ToleranceMillimeters).IsEqualTo(StatedTolerance).Within(1e-14);

        var record = read.Record;
        record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That((record.Faces.Length, record.Edges.Length, record.Vertices.Length, record.Loops.Length))
            .IsEqualTo((1, 4, 4, 1));
        await Assert.That(record.Edges.All(edge => Math.Abs(edge.Tolerance - 3 * Offset) < 1e-10)).IsTrue();
        await Assert.That(record.Vertices.All(vertex => Math.Abs(vertex.Tolerance - 3 * Offset) < 1e-10)).IsTrue();
        await Assert.That(record.Loops.Single().Trims.All(trim => trim.ParameterCurve is SplineCurve2dRecord { Degree: 1 }))
            .IsTrue();

        var topology = BrepConverter.ToKernel(record, validateTopology: true);
        var face = topology.GetFace(new(0));
        await Assert.That(face.NurbsForm.Evaluate(.5, .5).Z).IsEqualTo(5.25 + Offset).Within(1e-12);
        var loop = topology.GetLoop(face.Loops[0]);
        for (var i = 0; i < loop.TrimCount; i++)
        {
            var trim = loop.GetTrim(i);
            var edge = topology.GetEdge(trim.Edge!.Value);
            for (var station = 0; station <= 4; station++)
            {
                var parameter = edge.Interval.Evaluate(station / 4d);
                var side = station == 4 ? SplineKnotSide.Left : SplineKnotSide.Right;
                var uv = trim.ParameterCurve.Evaluate(parameter, side);
                var lifted = face.NurbsForm.Evaluate(uv.X, uv.Y);
                var authored = edge.Curve.Evaluate(parameter, side);
                await Assert.That(lifted.X).IsEqualTo(authored.X).Within(1e-12);
                await Assert.That(lifted.Y).IsEqualTo(authored.Y).Within(1e-12);
                await Assert.That(lifted.Z - authored.Z).IsEqualTo(Offset).Within(1e-12);
            }
        }
    }

    /// <summary>Leaves trimmed, excessive-gap and matching authored-pcurve cases on ordinary recovery.</summary>
    [Test]
    [Arguments("bulged", Offset, false)]
    [Arguments("triangle", Offset, false)]
    [Arguments("hole", Offset, false)]
    [Arguments("whole", .002, false)]
    [Arguments("whole", Offset, true)]
    public async Task Should_keep_refusing_boundaries_outside_the_whole_patch_proof(string boundary, double lift,
        bool authoredPcurve)
    {
        var result = StepGeometryReader.ReadSolids(PatchSheet(lift, boundary, authoredPcurve: authoredPcurve));
        await Assert.That(result.Bodies.IsEmpty).IsTrue();
        await Assert.That(result.Failures.Length).IsEqualTo(1);
        if (!authoredPcurve)
            await Assert.That(result.Failures[0].Message).Contains("A spline face bound has no usable parameter loop.");
    }

    /// <summary>Keeps the original degree of a matching authored trim on the zero-gap control.</summary>
    [Test]
    public async Task Should_keep_the_authored_trim_on_the_coincident_patch()
    {
        var result = StepGeometryReader.ReadSolids(PatchSheet(0, "whole", authoredPcurve: true));
        await Assert.That(result.Failures.IsEmpty).IsTrue().Because(string.Join(" | ", result.Failures.Select(failure => failure.Message)));
        var record = result.Bodies.Single().Record;
        await Assert.That(record.Loops.Single().Trims.Count(trim => trim.ParameterCurve is SplineCurve2dRecord { Degree: 2 }))
            .IsEqualTo(1);
        await Assert.That(record.Edges.All(edge => edge.Tolerance == StatedTolerance)).IsTrue();
    }

    /// <summary>Covers each edge separately and keeps the larger incident tolerance at each vertex.</summary>
    [Test]
    public async Task Should_keep_per_edge_tolerances_and_the_incident_vertex_maximum()
    {
        var result = StepGeometryReader.ReadSolids(PatchSheet(Offset, "whole", liftAtP11: 2 * Offset));
        await Assert.That(result.Failures.IsEmpty).IsTrue().Because(string.Join(" | ", result.Failures.Select(failure => failure.Message)));
        var body = result.Bodies.Single();
        await Assert.That(body.Notes.Single(n => n.Contains("edges lie off", StringComparison.Ordinal))).IsEqualTo(
            "4 edges lie off their faces' surfaces by more than 0.00001 mm: their tolerances are the gaps they have (up to 1.200e-4 mm)");
        var record = body.Record;
        var liftedCorner = record.Vertices.Select((vertex, index) => (vertex.Point, Index: index))
            .Single(item => item.Point.X == 10 && item.Point.Y == 10).Index;
        var higher = record.Edges.Where(edge => edge.StartVertex == liftedCorner || edge.EndVertex == liftedCorner).ToArray();
        var lower = record.Edges.Where(edge => edge.StartVertex != liftedCorner && edge.EndVertex != liftedCorner).ToArray();
        await Assert.That((lower.Length, higher.Length)).IsEqualTo((2, 2));
        foreach (var edge in lower)
            await Assert.That(edge.Tolerance).IsEqualTo(3 * Offset).Within(1e-10);
        foreach (var edge in higher)
            await Assert.That(edge.Tolerance).IsEqualTo(6 * Offset).Within(1e-10);

        foreach (var vertex in record.Vertices)
        {
            var maximum = vertex.Point.X == 0 && vertex.Point.Y == 0 ? 3 * Offset : 6 * Offset;
            await Assert.That(vertex.Tolerance).IsEqualTo(maximum).Within(1e-10);
        }
    }

    /// <summary>Completes both shell sides of a bounded STEP sheet without changing the authored face or its trim incidences.</summary>
    [Test]
    public async Task Should_convert_the_compact_open_sheet_into_a_valid_kernel_shell()
    {
        var result = StepGeometryReader.ReadSolids(PatchSheet(0, "whole", authoredPcurve: true));
        await Assert.That(result.Failures.IsEmpty).IsTrue().Because(string.Join(" | ", result.Failures.Select(failure => failure.Message)));
        var record = result.Bodies.Single().Record;
        // The pinned STEP provider records the full working allowance on the sheet and every entity.
        await Assert.That(record.Tolerance!.Value).IsEqualTo(StatedTolerance);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var shellUse = record.Regions.Single().Shells.Single();
        var front = record.Shells.Single().Faces.Single();
        var primary = new BrepFaceUse(new(front.Face), front.IsReversed ^ shellUse.IsReversed);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That((body.Shells.Length, body.Faces.Length, body.Edges.Length, body.Vertices.Length)).IsEqualTo((1, 1, 4, 4));
        await Assert.That(body.Shells[0].Faces.Length).IsEqualTo(2);
        await Assert.That(body.Shells[0].Faces[0]).IsEqualTo(primary);
        await Assert.That(body.Shells[0].Faces[1]).IsEqualTo(primary with { IsReversed = !primary.IsReversed });
        var validation = body.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(validation.GeometryChecked).IsTrue();
        await Assert.That(validation.IsValid).IsTrue();

        var face = body.GetFace(primary.Face);
        await Assert.That(face.NurbsForm.Evaluate(.5, .5).Z).IsEqualTo(5.25).Within(1e-12);
        var loop = body.GetLoop(face.Loops[0]);
        var authored = record.Loops.Single();
        await Assert.That(loop.TrimCount).IsEqualTo(authored.Trims.Length);
        var measuredVertexGaps = new double[record.Vertices.Length];
        for (var i = 0; i < authored.Trims.Length; i++)
        {
            var use = loop.Edges[i];
            var trim = authored.Trims[i];
            var edge = record.Edges[trim.Edge!.Value];
            await Assert.That(use.Edge.Index).IsEqualTo(trim.Edge!.Value);
            await Assert.That(use.IsReversed).IsEqualTo(trim.IsReversed);
            await Assert.That(body.GetEdge(use.Edge).Interval).IsEqualTo(new ParameterInterval(edge.Start, edge.End));
            await Assert.That(edge.Tolerance).IsEqualTo(StatedTolerance);
            var geometry = body.CheckEdgeGeometry(use.Edge);
            await Assert.That(geometry.Issues).IsEqualTo(BrepEdgeGeometryIssues.None);
            RecordGap(edge.StartVertex!.Value, geometry.StartGap!.Value);
            RecordGap(edge.EndVertex!.Value, geometry.EndGap!.Value);
            await Assert.That(body.GetRadialEdgeUses(use.Edge).Length).IsEqualTo(1);
            var uv = body.EvaluateParameterCurve(use, .5);
            var point = face.Surface.Evaluate(uv.X, uv.Y);
            await Assert.That(point.OffsetFrom(body.EvaluateEdgeUse(use, .5)).Length).IsLessThan(1e-10);
        }

        var inheritedLineGap = double.BitIncrement(10) - 10;
        double[] inheritedGaps = [0, 0, inheritedLineGap, inheritedLineGap];
        for (var i = 0; i < record.Vertices.Length; i++)
        {
            await Assert.That(measuredVertexGaps[i]).IsEqualTo(inheritedGaps[i]);
            var margin = 1.5 * measuredVertexGaps[i];
            var cover = Math.Max(margin, Math.Min(StatedTolerance, 4 * margin));
            await Assert.That(record.Vertices[i].Tolerance).IsEqualTo(Math.Max(StatedTolerance, cover));
        }

        void RecordGap(int vertex, double gap) =>
            measuredVertexGaps[vertex] = Math.Max(measuredVertexGaps[vertex], gap);
    }

    private static StepExchange PatchSheet(double lift, string boundary, bool reversedLines = false,
        bool authoredPcurve = false, double? liftAtP11 = null)
    {
        Point3d[] corners = [new(0, 0, 5), new(10, 0, 5), new(10, 10, 6), new(0, 10, 5)];
        var data = new StringBuilder();
        var next = 1UL;
        var p00 = Point(corners[0].Along(new(0, 0, 1), lift));
        var p01 = Point(corners[3].Along(new(0, 0, 1), lift));
        var p10 = Point(corners[1].Along(new(0, 0, 1), lift));
        var p11 = Point(corners[2].Along(new(0, 0, 1), liftAtP11 ?? lift));
        var patch = Add($"B_SPLINE_SURFACE_WITH_KNOTS('',1,1,((#{p00},#{p01}),(#{p10},#{p11})),.UNSPECIFIED.,.F.,.F.,.F.,(2,2),(2,2),(0.,1.),(0.,1.),.UNSPECIFIED.)");
        var vertices = corners.Select(Vertex).ToArray();
        var uses = new List<ulong> { LineUse(corners[0], corners[1], vertices[0], vertices[1], authoredPcurve),
            LineUse(corners[1], corners[2], vertices[1], vertices[2]) };
        if (boundary == "triangle")
            uses.Add(LineUse(corners[2], corners[0], vertices[2], vertices[0]));
        else
        {
            uses.Add(LineUse(corners[2], corners[3], vertices[2], vertices[3]));
            uses.Add(boundary == "bulged" ? BulgeUse() : LineUse(corners[3], corners[0], vertices[3], vertices[0]));
        }

        var outer = Bound(uses, "FACE_OUTER_BOUND");
        var bounds = new List<ulong> { outer };
        if (boundary == "hole")
        {
            Point3d[] hole = [new(4, 4, 5.16), new(4, 6, 5.24), new(6, 6, 5.36), new(6, 4, 5.24)];
            var holeVertices = hole.Select(Vertex).ToArray();
            var holeUses = new ulong[hole.Length];
            for (var i = 0; i < hole.Length; i++)
            {
                var j = (i + 1) % hole.Length;
                holeUses[i] = LineUse(hole[i], hole[j], holeVertices[i], holeVertices[j]);
            }
            bounds.Add(Bound(holeUses, "FACE_BOUND"));
        }
        var face = Add($"ADVANCED_FACE('',({References(bounds)}),#{patch},.T.)");
        var shell = Add($"OPEN_SHELL('',(#{face}))");
        var model = Add($"SHELL_BASED_SURFACE_MODEL('patch',(#{shell}))");
        var length = Add("(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.))");
        var angle = Add("(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.RADIAN.))");
        var solidAngle = Add("(NAMED_UNIT(*)SI_UNIT($,.STERADIAN.)SOLID_ANGLE_UNIT())");
        var accuracy = Add($"UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE({Real(StatedTolerance)}),#{length},'distance_accuracy_value','')");
        var context = Add($"(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#{accuracy}))GLOBAL_UNIT_ASSIGNED_CONTEXT((#{length},#{angle},#{solidAngle}))REPRESENTATION_CONTEXT('',''))");
        Add($"ADVANCED_BREP_SHAPE_REPRESENTATION('',(#{model}),#{context})");
        return StepPart21.Parse("ISO-10303-21;\nHEADER;FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));ENDSEC;\nDATA;\n" +
            data + "ENDSEC;\nEND-ISO-10303-21;\n");

        ulong LineUse(Point3d first, Point3d last, ulong start, ulong end, bool withPcurve = false)
        {
            var (a, b) = reversedLines ? (last, first) : (first, last);
            var d = b.OffsetFrom(a);
            var origin = Point(a);
            var direction = Add($"DIRECTION('',({Real(d.X)},{Real(d.Y)},{Real(d.Z)}))");
            var vector = Add($"VECTOR('',#{direction},{Real(d.Length)})");
            var line = Add($"LINE('',#{origin},#{vector})");
            if (withPcurve)
            {
                var c0 = Add("CARTESIAN_POINT('',(0.,0.))");
                var c1 = Add("CARTESIAN_POINT('',(0.5,0.))");
                var c2 = Add("CARTESIAN_POINT('',(1.,0.))");
                var curve = Add($"B_SPLINE_CURVE_WITH_KNOTS('',2,(#{c0},#{c1},#{c2}),.UNSPECIFIED.,.F.,.F.,(3,3),(0.,1.),.UNSPECIFIED.)");
                var chart = Add("(GEOMETRIC_REPRESENTATION_CONTEXT(2)REPRESENTATION_CONTEXT('',''))");
                var definition = Add($"DEFINITIONAL_REPRESENTATION('',(#{curve}),#{chart})");
                var trim = Add($"PCURVE('',#{patch},#{definition})");
                line = Add($"SURFACE_CURVE('',#{line},(#{trim}),.CURVE_3D.)");
            }
            return reversedLines ? EdgeUse(end, start, line, ".F.") : EdgeUse(start, end, line, ".T.");
        }

        ulong BulgeUse()
        {
            ulong[] controls = [Point(corners[3]), Point(new(8d / 3, 20d / 3, 5 + .8 / 3)),
                Point(new(8d / 3, 10d / 3, 5)), Point(corners[0])];
            var spline = Add($"B_SPLINE_CURVE_WITH_KNOTS('',3,({References(controls)}),.UNSPECIFIED.,.F.,.F.,(4,4),(0.,1.),.UNSPECIFIED.)");
            return EdgeUse(vertices[3], vertices[0], spline, ".T.");
        }

        ulong EdgeUse(ulong start, ulong end, ulong support, string orientation)
        {
            var edge = Add($"EDGE_CURVE('',#{start},#{end},#{support},.T.)");
            return Add($"ORIENTED_EDGE('',*,*,#{edge},{orientation})");
        }

        ulong Bound(IEnumerable<ulong> edges, string kind)
        {
            var loop = Add($"EDGE_LOOP('',({References(edges)}))");
            return Add($"{kind}('',#{loop},.T.)");
        }

        ulong Add(string entity)
        {
            var id = next++;
            data.Append('#').Append(id).Append('=').Append(entity).Append(";\n");
            return id;
        }

        ulong Vertex(Point3d point) => Add($"VERTEX_POINT('',#{Point(point)})");
        ulong Point(Point3d point) => Add($"CARTESIAN_POINT('',({Real(point.X)},{Real(point.Y)},{Real(point.Z)}))");
        static string References(IEnumerable<ulong> ids) => string.Join(",", ids.Select(id => $"#{id}"));
        static string Real(double value) => StepPart21Writer.FormatReal(value);
    }
}
