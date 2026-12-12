// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts a_vertex_gap_the_stated_tolerance_covers_stays_covered_when_read_finer in solidcore-step/src/topology_tests.rs.

using System.Text;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepFinerVertexReachTests
{
    private const double StepHeight = .0003;

    /// <summary>Retains the stated uncertainty as a cap on an endpoint allowance when the body is read finer.</summary>
    [Test]
    [Arguments(0d, .001, .000075, true)]
    [Arguments(.0001, .001, .0006, true)]
    [Arguments(.00024, .001, .001, true)]
    [Arguments(.0001, .0005, .0005, true)]
    [Arguments(.00026, .001, .001, false)]
    [Arguments(.00013, .0005, .0005, false)]
    public async Task Should_keep_the_pinned_vertex_allowance_during_a_finer_read(double gap, double stated,
        double expectedReach, bool nativeGapCovered)
    {
        var result = StepGeometryReader.ReadSolids(StepPart21.Parse(SteppedBox(gap, stated)));
        await Assert.That(result.Failures.Select(failure => failure.Message).ToArray()).IsEmpty();
        var imported = result.Bodies.Single();
        var record = imported.Record;
        await Assert.That(imported.ToleranceMillimeters).IsEqualTo(StepHeight / 4).Within(1e-14);
        await Assert.That(record.Tolerance!.Value).IsEqualTo(imported.ToleranceMillimeters);
        await Assert.That(record.Edges.All(edge => edge.Tolerance >= imported.ToleranceMillimeters)).IsTrue();
        await Assert.That(imported.Notes.Any(note => note.Contains("resolve its short edges", StringComparison.Ordinal))).IsTrue();
        await Assert.That((record.Faces.Length, record.Edges.Length, record.Vertices.Length)).IsEqualTo((8, 18, 12));

        var vertex = record.Vertices.Single(item => item.Point.X == 10 && item.Point.Y == 0 && item.Point.Z == gap);
        await Assert.That(vertex.Tolerance).IsEqualTo(expectedReach).Within(1e-13);
        // SolidCore checks the vertex gap against one quarter of its record allowance.
        await Assert.That(4 * gap <= vertex.Tolerance).IsEqualTo(nativeGapCovered);

        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.GetVolume(1e-9)).IsEqualTo(1000.015).Within(1e-8);
    }

    /// <summary>Retains the existing endpoint allowance when the working uncertainty is already fine enough.</summary>
    [Test]
    public async Task Should_keep_the_stated_read_when_the_short_edge_requires_no_retry()
    {
        const double stated = .0001;
        const double gap = .00002;
        var result = StepGeometryReader.ReadSolids(StepPart21.Parse(SteppedBox(gap, stated)));

        await Assert.That(result.Failures.Select(failure => failure.Message).ToArray()).IsEmpty();
        var imported = result.Bodies.Single();
        await Assert.That(imported.ToleranceMillimeters).IsEqualTo(stated).Within(1e-14);
        await Assert.That(imported.Notes.Any(note => note.Contains("resolve its short edges", StringComparison.Ordinal))).IsFalse();
        var vertex = imported.Record.Vertices.Single(item => item.Point.X == 10 && item.Point.Y == 0 && item.Point.Z == gap);
        await Assert.That(vertex.Tolerance).IsEqualTo(stated).Within(1e-14);
    }

    private static string SteppedBox(double gap, double stated)
    {
        var top = 10 + StepHeight;
        Point3d[] points =
        [
            new(0, 0, 0), new(10, 0, 0), new(10, 10, 0), new(0, 10, 0),
            new(0, 0, 10), new(10, 0, 10), new(10, 5, 10), new(0, 5, 10),
            new(0, 5, top), new(10, 5, top), new(10, 10, top), new(0, 10, top),
        ];
        int[][] cycles =
        [
            [0, 3, 2, 1], [4, 5, 6, 7], [7, 6, 9, 8], [8, 9, 10, 11],
            [0, 1, 5, 4], [2, 3, 11, 10], [1, 2, 10, 9, 6, 5], [0, 4, 7, 8, 11, 3],
        ];
        var data = new StringBuilder();
        var next = 1UL;
        var vertices = points.Select((point, index) => Add($"VERTEX_POINT('',#{Point(index == 1 ? new(10, 0, gap) : point)})")).ToArray();
        var edges = new Dictionary<(int Start, int End), ulong>();
        var faces = new List<ulong>(cycles.Length);

        foreach (var cycle in cycles)
        {
            var uses = new List<ulong>(cycle.Length);
            for (var i = 0; i < cycle.Length; i++)
            {
                var start = cycle[i];
                var end = cycle[(i + 1) % cycle.Length];
                var forward = start < end;
                var key = forward ? (start, end) : (end, start);
                if (!edges.TryGetValue(key, out var edge))
                {
                    edge = Edge(key.Item1, key.Item2);
                    edges.Add(key, edge);
                }
                uses.Add(Add($"ORIENTED_EDGE('',*,*,#{edge},{(forward ? ".T." : ".F.")})"));
            }
            var loop = Add($"EDGE_LOOP('',({References(uses)}))");
            var bound = Add($"FACE_OUTER_BOUND('',#{loop},.T.)");
            var first = points[cycle[0]];
            var second = points[cycle[1]];
            var x = Difference(second, first);
            var z = x.Cross(Difference(points[cycle[2]], second));
            var placement = Add($"AXIS2_PLACEMENT_3D('',#{Point(first)},#{Direction(z)},#{Direction(x)})");
            var plane = Add($"PLANE('',#{placement})");
            faces.Add(Add($"ADVANCED_FACE('',(#{bound}),#{plane},.T.)"));
        }

        var shell = Add($"CLOSED_SHELL('',({References(faces)}))");
        var solid = Add($"MANIFOLD_SOLID_BREP('stepped',#{shell})");
        var length = Add("(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.))");
        var angle = Add("(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.RADIAN.))");
        var solidAngle = Add("(NAMED_UNIT(*)SI_UNIT($,.STERADIAN.)SOLID_ANGLE_UNIT())");
        var accuracy = Add($"UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE({Real(stated)}),#{length},'distance_accuracy_value','')");
        var context = Add($"(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#{accuracy}))GLOBAL_UNIT_ASSIGNED_CONTEXT((#{length},#{angle},#{solidAngle}))REPRESENTATION_CONTEXT('',''))");
        Add($"ADVANCED_BREP_SHAPE_REPRESENTATION('',(#{solid}),#{context})");
        return "ISO-10303-21;\nHEADER;FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));ENDSEC;\nDATA;\n" + data + "ENDSEC;\nEND-ISO-10303-21;\n";

        ulong Edge(int start, int end)
        {
            var vector = Add($"VECTOR('',#{Direction(Difference(points[end], points[start]))},1.)");
            var line = Add($"LINE('',#{Point(points[start])},#{vector})");
            return Add($"EDGE_CURVE('',#{vertices[start]},#{vertices[end]},#{line},.T.)");
        }

        ulong Add(string entity)
        {
            var id = next++;
            data.Append('#').Append(id).Append('=').Append(entity).Append(";\n");
            return id;
        }

        ulong Point(Point3d point) => Add($"CARTESIAN_POINT('',({Real(point.X)},{Real(point.Y)},{Real(point.Z)}))");

        ulong Direction(Vector3d direction) =>
            Add($"DIRECTION('',({Real(direction.X)},{Real(direction.Y)},{Real(direction.Z)}))");

        static Vector3d Difference(Point3d a, Point3d b) => new(a.X - b.X, a.Y - b.Y, a.Z - b.Z);

        static string References(IEnumerable<ulong> ids) => string.Join(",", ids.Select(id => $"#{id}"));

        static string Real(double value) => StepPart21Writer.FormatReal(value);
    }
}
