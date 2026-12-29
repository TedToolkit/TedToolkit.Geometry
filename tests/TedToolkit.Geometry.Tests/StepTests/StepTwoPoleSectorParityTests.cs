// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-step/src/topology_tests.rs::vase and its five orientation and volume tests (#33963).

using System.Text;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepTwoPoleSectorParityTests
{
    // The cubic meridian has r=30t(1-t), z=-10+60t²-40t³. Integrating r² dz/2
    // gives an independent volume per radian, including for a sector wider than π.
    private const double VolumePerRadian = 2700d / 7;

    [Test]
    [Arguments(.2)]
    [Arguments(1.2)]
    [Arguments(3d)]
    [Arguments(Math.PI - 1e-3)]
    [Arguments(Math.PI)]
    [Arguments(Math.PI + 1e-3)]
    [Arguments(3.2)]
    [Arguments(4.7)]
    [Arguments(6.2)]
    public async Task Should_keep_the_authored_turn_between_two_poles_when_both_flats_agree(double width)
    {
        var solid = await Read(Sector(width));
        var expected = VolumePerRadian * width;
        await CheckVolume(solid, expected, 1e-8 * expected);
        await Assert.That(solid.Notes.Any(HasTurn)).IsFalse().Because(string.Join(" | ", solid.Notes));
    }

    [Test]
    [Arguments(.2, false)]
    [Arguments(.2, true)]
    [Arguments(1.2, false)]
    [Arguments(1.2, true)]
    [Arguments(3d, false)]
    [Arguments(3d, true)]
    public async Task Should_repair_only_the_curved_face_when_its_bound_or_its_sense_is_wrong(double width, bool sense)
    {
        var solid = await Read(Sector(width, sense ? Fault.Sense : Fault.Loop));
        var expected = VolumePerRadian * width;
        await CheckVolume(solid, expected, 1e-8 * expected);
        await Assert.That(solid.Notes.Any(note => note.Contains("1 faces turned over", StringComparison.Ordinal)))
            .IsTrue().Because(string.Join(" | ", solid.Notes));
    }

    [Test]
    public async Task Should_repair_three_loops_when_neither_flat_has_a_reliable_winding()
    {
        var solid = await Read(Sector(1.2, Fault.Loops));
        await Assert.That(solid.Notes.Any(note => note.Contains("3 faces turned over", StringComparison.Ordinal)))
            .IsTrue().Because(string.Join(" | ", solid.Notes));
    }

    [Test]
    public async Task Should_fall_back_to_the_nearest_arc_when_the_two_adjacent_flats_disagree()
    {
        await CheckVolume(await Read(Sector(1.2, Fault.Flat)), VolumePerRadian * 1.2, 1e-5);
        // The upstream wide control checks only the magnitude. The bounds disagree,
        // so it selects the complementary arc without requiring a successful full check.
        var wide = await Read(Sector(4.7, Fault.Flat));
        var body = BrepConverter.ToKernel(wide.Record, validateTopology: true);
        var volume = body.GetVolume(relativeTolerance: 1e-9);
        await Assert.That(Math.Abs(Math.Abs(volume) - VolumePerRadian * (Math.Tau - 4.7))).IsLessThan(1e-5);
    }

    [Test]
    [Arguments(1.2, true)]
    [Arguments(1.2, false)]
    [Arguments(4.7, true)]
    [Arguments(4.7, false)]
    public async Task Should_subtract_the_entire_sector_for_either_cavity_shell_orientation(double width, bool orientation)
    {
        var solid = await Read(Sector(width, cavity: orientation));
        await Assert.That(solid.Record.Shells.Length).IsEqualTo(2);
        await CheckVolume(solid, 64000 - VolumePerRadian * width, 1e-5);
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_join_two_mutually_adjacent_sectors_into_one_turn(bool duplicateSupport)
    {
        var solid = await Read(Sector(4.7, Fault.Complement, duplicateSupport: duplicateSupport));
        await Assert.That(solid.Record.Faces.Length).IsEqualTo(2);
        await CheckVolume(solid, VolumePerRadian * Math.Tau, 1e-5);
        await Assert.That(solid.Notes.Any(HasTurn)).IsFalse().Because(string.Join(" | ", solid.Notes));
    }

    private static bool HasTurn(string note) => note.Contains("turned", StringComparison.Ordinal);

    private static async Task StepBodyCheck(StepImportedBody solid)
    {
        var record = solid.Record;
        record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(solid.FindTopologyIssues().IsEmpty).IsTrue();
        // Each boundary component is a sphere topologically. A collapsed polar trim
        // represents a vertex already counted in V, not an additional spatial edge.
        await Assert.That(record.Vertices.Length - record.Edges.Length + record.Faces.Length)
            .IsEqualTo(2 * record.Shells.Length);
        var directed = record.Shells.SelectMany(shell => shell.Faces).SelectMany(side =>
            record.Faces[side.Face].Loops.SelectMany(loop => record.Loops[loop].Trims)
                .Where(trim => trim.Edge.HasValue)
                .Select(trim => (Edge: trim.Edge!.Value, Reverse: trim.IsReversed ^ side.IsReversed)))
            .GroupBy(use => use.Edge).ToArray();
        await Assert.That(directed.Length).IsEqualTo(record.Edges.Length);
        await Assert.That(directed.All(uses => uses.Count() == 2 && uses.Count(use => use.Reverse) == 1)).IsTrue();
    }

    private static async Task<StepImportedBody> Read(StepExchange exchange)
    {
        var result = StepGeometryReader.ReadSolids(exchange);
        await Assert.That(result.Failures.IsEmpty).IsTrue().Because(string.Join(" | ", result.Failures.Select(f => f.Message)));
        var solid = result.Bodies.Single();
        await StepBodyCheck(solid);
        return solid;
    }

    private static async Task CheckVolume(StepImportedBody solid, double expected, double error)
    {
        var body = BrepConverter.ToKernel(solid.Record, validateTopology: true);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(Math.Abs(body.GetVolume(relativeTolerance: 1e-9) - expected)).IsLessThan(error);
    }

    private enum Fault { None, Loop, Sense, Flat, Loops, Complement }

    // topology_tests.rs::vase. The spline, two flats and seam share STEP edge and
    // vertex IDs. No PCURVE or precomputed angular interval selects a chart branch.
    private static StepExchange Sector(double width, Fault fault = Fault.None, bool? cavity = null, bool duplicateSupport = false)
    {
        var file = new Entities();
        var outer = cavity.HasValue ? file.Block() : 0;
        Point3d low = new(0, 0, -10);
        Point3d high = new(0, 0, 10);
        var a = file.Vertex(low);
        var b = file.Vertex(high);
        var (sine, cosine) = Math.SinCos(width);
        var first = Profile(1, 0);
        var last = Profile(cosine, sine);
        var start = file.Add($"EDGE_CURVE('',#{a},#{b},#{first},.T.)");
        var end = file.Add($"EDGE_CURVE('',#{a},#{b},#{last},.T.)");
        var axis = file.Add($"AXIS1_PLACEMENT('',#{file.Point(default)},#{file.Direction(new(0, 0, 1))})");
        var surface = file.Add($"SURFACE_OF_REVOLUTION('',#{first},#{axis})");
        var wall = file.Face(surface, fault != Fault.Sense, fault is not (Fault.Loop or Fault.Loops),
            [file.Use(end, true), file.Use(start, false)]);
        if (fault == Fault.Complement)
        {
            var other = duplicateSupport ? file.Add($"SURFACE_OF_REVOLUTION('',#{Profile(1, 0)},#{axis})") : surface;
            var rest = file.Face(other, true, true, [file.Use(start, true), file.Use(end, false)]);
            return file.Exchange(file.ClosedShell([wall, rest]));
        }

        var center = file.Line(a, low, b, high);
        var front = file.Face(file.Plane(default, new(0, -1, 0), new(1, 0, 0)), true,
            fault is not (Fault.Flat or Fault.Loops), [file.Use(start, true), file.Use(center, false)]);
        var back = file.Face(file.Plane(default, new(-sine, cosine, 0), new(cosine, sine, 0)), true,
            fault != Fault.Loops, [file.Use(center, true), file.Use(end, false)]);
        var shell = file.ClosedShell([wall, front, back]);
        if (cavity is not { } forward)
            return file.Exchange(shell);

        var inner = file.Add($"ORIENTED_CLOSED_SHELL('',*,#{shell},{Flag(forward)})");
        return file.Exchange(outer, inner);

        ulong Profile(double x, double y)
        {
            var p = file.Point(low);
            var q = file.Point(new(10 * x, 10 * y, -10));
            var r = file.Point(new(10 * x, 10 * y, 10));
            var s = file.Point(high);
            return file.Add($"B_SPLINE_CURVE_WITH_KNOTS('',3,(#{p},#{q},#{r},#{s}),.UNSPECIFIED.,.F.,.F.,(4,4),(0.,1.),.UNSPECIFIED.)");
        }
    }

    private static string Flag(bool value) => value ? ".T." : ".F.";

    private sealed class Entities
    {
        private readonly StringBuilder _entries = new();
        private ulong _next;

        internal ulong Add(string entity)
        {
            var id = ++_next;
            _entries.Append('#').Append(id).Append('=').Append(entity).Append(";\n");
            return id;
        }

        internal ulong Point(Point3d p) => Add($"CARTESIAN_POINT('',({Real(p.X)},{Real(p.Y)},{Real(p.Z)}))");
        internal ulong Direction(Vector3d d) => Add($"DIRECTION('',({Real(d.X)},{Real(d.Y)},{Real(d.Z)}))");
        internal ulong Vertex(Point3d p) => Add($"VERTEX_POINT('',#{Point(p)})");
        internal ulong Use(ulong edge, bool forward) => Add($"ORIENTED_EDGE('',*,*,#{edge},{Flag(forward)})");
        internal ulong ClosedShell(ulong[] faces) => Add($"CLOSED_SHELL('',({Refs(faces)}))");

        internal ulong Line(ulong start, Point3d a, ulong end, Point3d b)
        {
            var vector = Add($"VECTOR('',#{Direction(b.OffsetFrom(a))},1.)");
            var support = Add($"LINE('',#{Point(a)},#{vector})");
            return Add($"EDGE_CURVE('',#{start},#{end},#{support},.T.)");
        }

        internal ulong Plane(Point3d center, Vector3d normal, Vector3d x)
        {
            var axis = Add($"AXIS2_PLACEMENT_3D('',#{Point(center)},#{Direction(normal)},#{Direction(x)})");
            return Add($"PLANE('',#{axis})");
        }

        internal ulong Face(ulong support, bool sameSense, bool orientation, ulong[] uses)
        {
            var loop = Add($"EDGE_LOOP('',({Refs(uses)}))");
            var bound = Add($"FACE_OUTER_BOUND('',#{loop},{Flag(orientation)})");
            return Add($"ADVANCED_FACE('',(#{bound}),#{support},{Flag(sameSense)})");
        }

        // The default pin box uses increasing vertex IDs for all 12 edge carriers
        // and outward bounds on six planes. Both cavity senses use the same outer shell.
        internal ulong Block()
        {
            var corners = Enumerable.Range(0, 8).Select(i =>
                new Point3d((i & 1) == 0 ? -20 : 20, (i & 2) == 0 ? -20 : 20, (i & 4) == 0 ? -20 : 20)).ToArray();
            var vertices = corners.Select(Vertex).ToArray();
            Vector3d[] axes = [new(1, 0, 0), new(0, 1, 0), new(0, 0, 1)];
            var edges = new Dictionary<(int Low, int High), ulong>();
            var faces = new List<ulong>();
            for (var axis = 0; axis < 3; axis++)
            for (var side = 0; side < 2; side++)
            {
                var u = (axis + 1) % 3;
                var v = (axis + 2) % 3;
                var origin = side << axis;
                int[] cornersOfFace = [origin, origin | (1 << u), origin | (1 << u) | (1 << v), origin | (1 << v)];
                if (side == 0)
                    Array.Reverse(cornersOfFace);
                var uses = new ulong[4];
                for (var j = 0; j < uses.Length; j++)
                {
                    var from = cornersOfFace[j];
                    var to = cornersOfFace[(j + 1) % 4];
                    var key = (Math.Min(from, to), Math.Max(from, to));
                    if (!edges.TryGetValue(key, out var id))
                    {
                        id = Line(vertices[key.Item1], corners[key.Item1], vertices[key.Item2], corners[key.Item2]);
                        edges.Add(key, id);
                    }
                    uses[j] = Use(id, from < to);
                }
                var normal = axes[axis].Scale(side == 0 ? -1 : 1);
                var support = Plane(default(Point3d).Along(normal, 20), normal, axes[u]);
                faces.Add(Face(support, true, true, uses));
            }
            return ClosedShell([.. faces]);
        }

        internal StepExchange Exchange(ulong shell, ulong? cavity = null)
        {
            var model = cavity is { } inner
                ? Add($"BREP_WITH_VOIDS('',#{shell},(#{inner}))")
                : Add($"MANIFOLD_SOLID_BREP('vase',#{shell})");
            var length = Add("(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.))");
            var angle = Add("(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.RADIAN.))");
            var solidAngle = Add("(NAMED_UNIT(*)SI_UNIT($,.STERADIAN.)SOLID_ANGLE_UNIT())");
            var uncertainty = Add($"UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-7),#{length},'distance_accuracy_value','')");
            var context = Add($"(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#{uncertainty}))GLOBAL_UNIT_ASSIGNED_CONTEXT((#{length},#{angle},#{solidAngle}))REPRESENTATION_CONTEXT('',''))");
            Add($"ADVANCED_BREP_SHAPE_REPRESENTATION('',(#{model}),#{context})");
            return StepPart21.Parse("ISO-10303-21;\nHEADER;FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));ENDSEC;\nDATA;\n" +
                _entries + "ENDSEC;\nEND-ISO-10303-21;\n");
        }

        private static string Refs(ulong[] ids) => string.Join(",", ids.Select(id => $"#{id}"));
        private static string Real(double value) => StepPart21Writer.FormatReal(value);
    }
}
