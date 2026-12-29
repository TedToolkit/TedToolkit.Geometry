// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-step/src/topology_tests.rs::a_ball_less_a_wedge_through_its_spheres_poles_keeps_its_part.
// See NOTICE.

using System.Text;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepSplitBallSideParityTests
{
    [Test]
    [Arguments("bottom edge", 0, 0, 0, true)]
    [Arguments("bottom edge", 10, 3, 17, true)]
    [Arguments("bottom edge", 10, 3, 17, false)]
    [Arguments("top edge", 0, 0, 0, true)]
    [Arguments("top edge", 10, 3, 17, true)]
    [Arguments("top edge", 10, 3, 17, false)]
    [Arguments("flat", 0, 0, 0, true)]
    [Arguments("flat", 10, 3, 17, true)]
    [Arguments("flat", 10, 3, 17, false)]
    [Arguments("inner upright edge", 0, 0, 0, true)]
    [Arguments("inner upright edge", 10, 3, 17, true)]
    [Arguments("inner upright edge", 10, 3, 17, false)]
    public async Task Should_keep_the_ball_outside_the_removed_wedge_with_or_without_an_authored_pole_vertex(
        string cut, int x, int y, int z, bool split)
    {
        var (exchange, removed) = Ball(cut, new(x, y, z), split);
        var imported = StepGeometryReader.ReadSolids(exchange);
        await Assert.That(imported.Failures.IsEmpty).IsTrue().Because(string.Join(" | ", imported.Failures.Select(f => f.Message)));
        var record = imported.Bodies.Single().Record;
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(body.IsManifoldSolid).IsTrue();

        // The two planar half disks together have area pi*r² regardless of the cut.
        // Keeping the wrong side gives the complementary volume for either quarter cut.
        const double radius = 2;
        var part = 1 - removed / Math.Tau;
        var volume = part * 4 / 3 * Math.PI * radius * radius * radius;
        var area = part * 4 * Math.PI * radius * radius + Math.PI * radius * radius;
        await Assert.That(Math.Abs(body.GetVolume(1e-9) - volume)).IsLessThan(1e-6 * volume);
        await Assert.That(Math.Abs(body.GetSurfaceArea(1e-9) - area)).IsLessThan(1e-6 * area);
    }

    private static (StepExchange Exchange, double RemovedAngle) Ball(string cut, Point3d center, bool split)
    {
        Vector3d x = new(1, 0, 0), y = new(0, 1, 0), z = new(0, 0, 1);
        var quarter = Math.PI / 2;
        (Vector3d diameter, Vector3d first, double angle, Vector3d? inside) = cut switch
        {
            "bottom edge" => (x, y, quarter, z.Scale(-1)),
            "top edge" => (x, z.Scale(-1), quarter, z),
            "flat" => (x, z.Scale(-1), Math.PI, (Vector3d?)null),
            "inner upright edge" => (z, x, 3 * quarter, null),
            _ => throw new ArgumentOutOfRangeException(nameof(cut)),
        };
        var up = diameter.Cross(first);
        var (sine, cosine) = Math.SinCos(angle);
        var second = first.Scale(cosine).Add(up.Scale(sine));
        var entities = new StringBuilder();
        var last = 0;
        var from = Vertex(diameter.Scale(-1));
        var to = Vertex(diameter);
        var vector = Add($"VECTOR('',#{Direction(diameter)},2.)");
        var line = Add($"LINE('',#{Point(center.Along(diameter, -2))},#{vector})");
        var straight = Edge(from, to, line);
        var a = Arc(first);
        var b = Arc(second);
        var rim = Run(a, true).ToList();
        if (inside is { } pole)
        {
            // This is the sphere's existing seam. Its two uses meet at a pole
            // and traverse the very same STEP edge on their way out and back.
            var guide = Circle(diameter.Cross(pole), diameter);
            var seam = Edge(to, Vertex(pole), guide);
            rim.Add(Use(seam, true));
            rim.Add(Use(seam, false));
        }
        rim.AddRange(Run(b, false));
        var support = Add($"SPHERICAL_SURFACE('',#{Frame(z, x)},2.)");
        var ball = Face(support, rim);
        var front = Face(Add($"PLANE('',#{Frame(up, diameter)})"), [.. Run(a, false), Use(straight, true)]);
        var back = Face(Add($"PLANE('',#{Frame(second.Cross(diameter), diameter)})"), [.. Run(b, true), Use(straight, false)]);
        var shell = Add($"CLOSED_SHELL('',(#{ball},#{front},#{back}))");
        var solid = Add($"MANIFOLD_SOLID_BREP('{cut}',#{shell})");
        var length = Add("(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.))");
        var angleUnit = Add("(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.RADIAN.))");
        var uncertainty = Add($"UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-7),#{length},'distance_accuracy_value','')");
        var context = Add($"(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#{uncertainty}))GLOBAL_UNIT_ASSIGNED_CONTEXT((#{length},#{angleUnit}))REPRESENTATION_CONTEXT('',''))");
        Add($"ADVANCED_BREP_SHAPE_REPRESENTATION('',(#{solid}),#{context})");
        return (StepPart21.Parse("ISO-10303-21;\nHEADER;FILE_SCHEMA(('AUTOMOTIVE_DESIGN'));ENDSEC;\nDATA;\n" +
            entities + "ENDSEC;\nEND-ISO-10303-21;\n"), angle);

        int Add(string entity)
        {
            var id = ++last;
            entities.Append('#').Append(id).Append('=').Append(entity).Append(";\n");
            return id;
        }

        int Point(Point3d p) => Add($"CARTESIAN_POINT('',({Real(p.X)},{Real(p.Y)},{Real(p.Z)}))");
        int Direction(Vector3d d) => Add($"DIRECTION('',({Real(d.X)},{Real(d.Y)},{Real(d.Z)}))");
        int Frame(Vector3d normal, Vector3d reference) =>
            Add($"AXIS2_PLACEMENT_3D('',#{Point(center)},#{Direction(normal)},#{Direction(reference)})");
        int Vertex(Vector3d offset) => Add($"VERTEX_POINT('',#{Point(center.Along(offset, 2))})");
        int Circle(Vector3d axis, Vector3d reference) => Add($"CIRCLE('',#{Frame(axis, reference)},2.)");
        int Edge(int start, int end, int curve) => Add($"EDGE_CURVE('',#{start},#{end},#{curve},.T.)");
        int Use(int edge, bool forward) => Add($"ORIENTED_EDGE('',*,*,#{edge},{(forward ? ".T." : ".F.")})");
        IEnumerable<int> Run(int[] edges, bool forward) =>
            (forward ? edges.AsEnumerable() : edges.Reverse()).Select(id => Use(id, forward));

        int[] Arc(Vector3d side)
        {
            var circle = Circle(diameter.Scale(-1).Cross(side), diameter.Scale(-1));
            if (!split || Math.Abs(side.Z) <= .999)
                return [Edge(from, to, circle)];
            var at = Vertex(side);
            return [Edge(from, at, circle), Edge(at, to, circle)];
        }

        int Face(int surface, IEnumerable<int> uses)
        {
            var ids = string.Join(",", uses.Select(id => $"#{id}"));
            var loop = Add($"EDGE_LOOP('',({ids}))");
            var bound = Add($"FACE_OUTER_BOUND('',#{loop},.T.)");
            return Add($"ADVANCED_FACE('',(#{bound}),#{surface},.T.)");
        }

        static string Real(double value) => StepPart21Writer.FormatReal(value);
    }
}
