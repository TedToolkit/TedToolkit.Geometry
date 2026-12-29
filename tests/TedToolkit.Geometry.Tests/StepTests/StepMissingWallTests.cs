// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the missing wall STEP builders and tests in solidcore-step/src/topology_tests.rs.

using System.Globalization;
using System.Text;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepMissingWallTests
{
    /// <summary>Restores the pinned pocket walls and preserves a tolerance-covered floor without new faces.</summary>
    [Test]
    [Arguments(0.5, 0d, 4, 24)]
    [Arguments(2d, 0d, 4, 24)]
    [Arguments(0.5, 2d, 8, 36)]
    [Arguments(1d, 3d, 8, 36)]
    [Arguments(0.1, 0d, 0, 16)]
    public async Task Should_restore_the_side_walls_of_a_pocket(double depth, double radius, int walls, int edges)
    {
        var fixture = Pocket(depth, radius);
        var volume = 12000 - depth * (200 - (4 - Math.PI) * radius * radius);

        var record = await CheckRecovered(fixture, walls, depth, 7 + walls, volume);
        await Assert.That(record.Edges.Length).IsEqualTo(edges);
        if (walls != 0)
            await Assert.That(record.Edges.All(edge => edge.Tolerance < 1e-3)).IsTrue();
    }

    /// <summary>Closes the ends of the cylinder flat with the bounded arc and its projected chord.</summary>
    [Test]
    [Arguments(0.5)]
    [Arguments(1.5)]
    public async Task Should_restore_the_ends_of_a_flat_on_a_rod(double depth)
    {
        const double radius = 10;
        var circularSegment = radius * radius * Math.Acos((radius - depth) / radius) -
            (radius - depth) * Math.Sqrt(2 * radius * depth - depth * depth);

        await CheckRecovered(RodFlat(depth), 2, depth, 6, Math.PI * radius * radius * 30 - 10 * circularSegment);
    }

    /// <summary>Builds the closed pocket's missing cylindrical band and its periodic seam.</summary>
    [Test]
    [Arguments(0.5)]
    [Arguments(3d)]
    public async Task Should_restore_the_wall_of_a_round_pocket(double depth) =>
        await CheckRecovered(RoundPocket(depth), 1, depth, 8, 12000 - depth * 25 * Math.PI);

    /// <summary>Leaves a floor beyond the maximum wall height refused or open.</summary>
    [Test]
    public async Task Should_refuse_a_floor_deeper_than_five_millimeters()
    {
        var fixture = Pocket(6, 0);
        var import = StepGeometryReader.ReadSolids(fixture.Exchange);
        await Assert.That(import.Failures.Any(failure => failure.EntityId == fixture.Body) ||
            import.Bodies.Any(body => body.EntityId == fixture.Body &&
                BrepConverter.ToKernel(body.Record).GetMaterialCensus() == (0, 0))).IsTrue();
        await Assert.That(import.Bodies.SelectMany(body => body.Notes).Any(IsWallNote)).IsFalse();
    }

    private static async Task<BrepRecord> CheckRecovered(WallFixture fixture, int wallCount, double depth,
        int faceCount, double volume)
    {
        var import = StepGeometryReader.ReadSolids(fixture.Exchange);
        await Assert.That(import.Failures.Select(failure => failure.Message).ToArray()).IsEmpty();
        var item = import.Bodies.Single();
        var notes = item.Notes.Where(IsWallNote).ToArray();
        if (wallCount == 0)
            await Assert.That(notes).IsEmpty();
        else
            await Assert.That(notes.Single()).StartsWith(FormattableString.Invariant($"{wallCount} walls of steps up to {depth:F3} mm deep"));
        var direct = new StepGeometryReader(fixture.Exchange, fixture.Context).ReadSolid(fixture.Body);
        foreach (var record in new[] { direct, item.Record })
        {
            record.ValidateTopology(requireMatchingTrimParameters: true);
            var body = BrepConverter.ToKernel(record);
            await Assert.That(record.Faces.Length).IsEqualTo(faceCount);
            await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 0));
            await Assert.That(body.IsManifoldSolid).IsTrue();
            await Assert.That(body.GetVolume()).IsEqualTo(volume).Within(1e-6 * volume);
            if (wallCount != 0)
                await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        }
        return item.Record;
    }

    private static bool IsWallNote(string note) => note.Contains(" walls of steps up to ", StringComparison.Ordinal);

    private static WallFixture Pocket(double depth, double radius)
    {
        var step = new WallStep();
        const double top = 10;
        (double X, double Y, double Angle)[] corners =
        [
            (30 - radius, 10 + radius, -Math.PI / 2),
            (30 - radius, 20 - radius, 0),
            (10 + radius, 20 - radius, Math.PI / 2),
            (10 + radius, 10 + radius, Math.PI),
        ];
        var vertices = new List<WallVertex>();
        foreach (var (x, y, angle) in corners)
        {
            vertices.Add(step.Vertex(new(x + radius * Math.Cos(angle), y + radius * Math.Sin(angle), top)));
            if (radius > 0)
                vertices.Add(step.Vertex(new(x + radius * Math.Cos(angle + Math.PI / 2),
                    y + radius * Math.Sin(angle + Math.PI / 2), top)));
        }
        var edges = new ulong[vertices.Count];
        for (var i = 0; i < edges.Length; i++)
        {
            var first = vertices[i];
            var next = vertices[(i + 1) % edges.Length];
            if (radius > 0 && i % 2 == 0)
            {
                var corner = corners[i / 2];
                edges[i] = step.CircularEdge(first, next, new(corner.X, corner.Y, top), radius);
            }
            else
                edges[i] = step.LineEdge(first, next);
        }
        return BlockWithPocket(step, edges, new(10, 10, top - depth), "pocket");
    }

    private static WallFixture RoundPocket(double depth)
    {
        var step = new WallStep();
        var seam = step.Vertex(new(25, 15, 10));
        var rim = step.CircularEdge(seam, seam, new(20, 15, 10), 5);

        return BlockWithPocket(step, [rim], new(20, 15, 10 - depth), "round pocket");
    }

    private static WallFixture BlockWithPocket(WallStep step, ulong[] rim, Point3d floor, string name)
    {
        var inner = step.Bound(rim.Reverse().Select(edge => step.Use(edge, false)).ToArray(), outer: false);
        var faces = step.BoxFaces(inner);
        var bound = step.Bound(Array.ConvertAll(rim, edge => step.Use(edge, true)));
        var plane = step.Plane(floor, new(0, 0, 1), new(1, 0, 0));
        faces.Add(step.Face([bound], plane));

        return step.Finish(faces, name);
    }

    private static WallFixture RodFlat(double depth)
    {
        var step = new WallStep();
        const double r = 10;
        var x = r - depth;
        var c = Math.Sqrt(r * r - x * x);
        var bottomSeam = step.Vertex(new(r, 0, 0));
        var topSeam = step.Vertex(new(r, 0, 30));
        var bottom = step.CircularEdge(bottomSeam, bottomSeam, new(0, 0, 0), r);
        var top = step.CircularEdge(topSeam, topSeam, new(0, 0, 30), r);
        var a = step.Vertex(new(-x, c, 10));
        var b = step.Vertex(new(-x, c, 20));
        var cc = step.Vertex(new(-x, -c, 20));
        var d = step.Vertex(new(-x, -c, 10));
        var ab = step.LineEdge(a, b);
        var cd = step.LineEdge(cc, d);
        var bc = step.CircularEdge(b, cc, new(0, 0, 20), r);
        var ad = step.CircularEdge(a, d, new(0, 0, 10), r);
        ulong[] sides =
        [
            step.Face([step.Bound([step.Use(bottom, false)])], step.Plane(new(0, 0, 0), new(0, 0, 1), new(1, 0, 0)), false),
            step.Face([step.Bound([step.Use(top, true)])], step.Plane(new(0, 0, 30), new(0, 0, 1), new(1, 0, 0))),
            step.Face(
            [
                step.Bound([step.Use(bottom, true)]),
                step.Bound([step.Use(top, false)], outer: false),
                step.Bound([step.Use(ab, true), step.Use(bc, true), step.Use(cd, true), step.Use(ad, false)], outer: false),
            ], step.Cylinder(r)),
            step.Face([step.Bound([step.Use(ab, false), step.Use(ad, true), step.Use(cd, false), step.Use(bc, false)])],
                step.Plane(new(-x, 0, 15), new(-1, 0, 0), new(0, -1, 0))),
        ];

        return step.Finish(sides, "flat");
    }

    private readonly record struct WallFixture(StepExchange Exchange, ulong Body, ulong Context);
    private readonly record struct WallVertex(ulong Id, Point3d Point);

    private sealed class WallStep
    {
        private readonly StringBuilder _data = new("ISO-10303-21;HEADER;FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));ENDSEC;DATA;");
        private ulong _next;

        internal WallFixture Finish(IEnumerable<ulong> faces, string name)
        {
            var shell = Add($"CLOSED_SHELL('',({Refs(faces)}))");
            var body = Add($"MANIFOLD_SOLID_BREP('{name}',#{shell})");
            var length = Add("(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.))");
            var angle = Add("(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.RADIAN.))");
            var solidAngle = Add("(NAMED_UNIT(*)SI_UNIT($,.STERADIAN.)SOLID_ANGLE_UNIT())");
            var uncertainty = Add($"UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.0E-5),#{length},'distance_accuracy_value','')");
            var context = Add($"(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#{uncertainty}))" +
                $"GLOBAL_UNIT_ASSIGNED_CONTEXT((#{length},#{angle},#{solidAngle}))REPRESENTATION_CONTEXT('',''))");
            Add($"ADVANCED_BREP_SHAPE_REPRESENTATION('',(#{body}),#{context})");
            _data.Append("ENDSEC;END-ISO-10303-21;");
            return new(StepPart21.Parse(_data.ToString()), body, context);
        }

        internal List<ulong> BoxFaces(ulong topHole)
        {
            var vertices = Enumerable.Range(0, 8).Select(i =>
                Vertex(new((i & 1) == 0 ? 0 : 40, (i & 2) == 0 ? 0 : 30, (i & 4) == 0 ? 0 : 10))).ToArray();
            var edges = new Dictionary<(int First, int Last), ulong>();
            var faces = new List<ulong>(7);
            double[] dimension = [40, 30, 10];
            for (var axis = 0; axis < 3; axis++)
            for (var side = 0; side < 2; side++)
            {
                var next = (axis + 1) % 3;
                var last = (axis + 2) % 3;
                var start = side << axis;
                int[] ring = [start, start | (1 << next), start | (1 << next) | (1 << last), start | (1 << last)];
                if (side == 0)
                    Array.Reverse(ring);
                var uses = new ulong[4];
                for (var i = 0; i < uses.Length; i++)
                {
                    var first = ring[i];
                    var second = ring[(i + 1) % ring.Length];
                    var key = (Math.Min(first, second), Math.Max(first, second));
                    if (!edges.TryGetValue(key, out var edge))
                        edges.Add(key, edge = LineEdge(vertices[key.Item1], vertices[key.Item2], edges.Count % 3 == 0 ? 1 : 2.5));
                    uses[i] = Use(edge, first == key.Item1);
                }
                var center = new[] { 20d, 15, 5 };
                center[axis] = side * dimension[axis];
                var plane = Plane(new(center[0], center[1], center[2]), Axis(axis).Scale(side == 0 ? -1 : 1), Axis(next));
                var outer = Bound(uses);
                faces.Add(Face(axis == 2 && side == 1 ? [outer, topHole] : [outer], plane));
            }
            return faces;

            static Vector3d Axis(int i) => i switch { 0 => new(1, 0, 0), 1 => new(0, 1, 0), _ => new(0, 0, 1) };
        }

        internal WallVertex Vertex(Point3d point) => new(Add($"VERTEX_POINT('',#{Point(point)})"), point);

        internal ulong LineEdge(WallVertex first, WallVertex last, double magnitude = 1)
        {
            var direction = Direction(last.Point.OffsetFrom(first.Point));
            var vector = Add($"VECTOR('',#{direction},{Real(magnitude)})");
            var line = Add($"LINE('',#{Point(first.Point)},#{vector})");
            return Add($"EDGE_CURVE('',#{first.Id},#{last.Id},#{line},.T.)");
        }

        internal ulong CircularEdge(WallVertex first, WallVertex last, Point3d center, double radius)
        {
            var frame = Placement(center, new(0, 0, 1), new(1, 0, 0));
            var circle = Add($"CIRCLE('',#{frame},{Real(radius)})");
            return Add($"EDGE_CURVE('',#{first.Id},#{last.Id},#{circle},.T.)");
        }

        internal ulong Use(ulong edge, bool forward) => Add($"ORIENTED_EDGE('',*,*,#{edge},{Flag(forward)})");

        internal ulong Bound(ulong[] uses, bool outer = true)
        {
            var loop = Add($"EDGE_LOOP('',({Refs(uses)}))");
            return Add($"{(outer ? "FACE_OUTER_BOUND" : "FACE_BOUND")}('',#{loop},.T.)");
        }

        internal ulong Face(ulong[] bounds, ulong surface, bool sameSense = true) =>
            Add($"ADVANCED_FACE('',({Refs(bounds)}),#{surface},{Flag(sameSense)})");

        internal ulong Plane(Point3d at, Vector3d normal, Vector3d x) => Add($"PLANE('',#{Placement(at, normal, x)})");

        internal ulong Cylinder(double radius) =>
            Add($"CYLINDRICAL_SURFACE('',#{Placement(default, new(0, 0, 1), new(1, 0, 0))},{Real(radius)})");

        private ulong Point(Point3d p) => Add($"CARTESIAN_POINT('',({Real(p.X)},{Real(p.Y)},{Real(p.Z)}))");
        private ulong Direction(Vector3d d) => Add($"DIRECTION('',({Real(d.X)},{Real(d.Y)},{Real(d.Z)}))");

        private ulong Placement(Point3d point, Vector3d normal, Vector3d x) =>
            Add($"AXIS2_PLACEMENT_3D('',#{Point(point)},#{Direction(normal)},#{Direction(x)})");

        private ulong Add(string entity)
        {
            var id = ++_next;
            _data.Append('#').Append(id).Append('=').Append(entity).Append(';');
            return id;
        }

        private static string Real(double value) => value.ToString("E17", CultureInfo.InvariantCulture);
        private static string Flag(bool flag) => flag ? ".T." : ".F.";
        private static string Refs(IEnumerable<ulong> ids) => string.Join(",", ids.Select(id => $"#{id}"));
    }
}
