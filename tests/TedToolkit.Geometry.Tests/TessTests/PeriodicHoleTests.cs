using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class PeriodicHoleTests
{
    [Test]
    public async Task Should_keep_the_same_hole_when_its_cylinder_trims_are_two_periods_away()
    {
        var cylinder = BrepPrimitives.CreateCylinder(Frame3d.Identity, 3, 5);
        var native = await SolidCoreReference.ReadObservations("mesh_refinement", "TEDTOOLKIT_MESH_REFINEMENT_SOLIDCORE_REFERENCE");
        var baseArea = 0d;
        foreach (var (turns, key) in new[] { (0, "periodic-hole-base"), (2, "periodic-hole-shifted") })
        {
            var (record, hole) = WithHole(cylinder, turns, 0, .2, .6);
            var mesh = BrepTessellator.TessellateAll(record, Settings());
            await CheckBoundary(mesh, hole, euler: -1, hasOpenRims: true);
            var measurement = HollowCylinderTests.MeasureMesh(mesh);
            await Assert.That(measurement.Euler).IsEqualTo((int)native[key][4]);
            await Assert.That(measurement.Area).IsEqualTo(native[key][5]).Within(.35);
            if (turns == 0)
                baseArea = measurement.Area;
            else
                await Assert.That(measurement.Area).IsEqualTo(baseArea).Within(.05);

            foreach (var t in mesh.Triangles)
            {
                var (a, b, c) = (mesh.Vertices[t.A], mesh.Vertices[t.B], mesh.Vertices[t.C]);
                var z = (a.Z + b.Z + c.Z) / 3;
                var angle = Math.Atan2(a.Y + b.Y + c.Y, a.X + b.X + c.X);
                await Assert.That(z is > 1.005 and < 2.995 && angle > Math.PI / 2 + .005 && angle < Math.PI - .005).IsFalse();
            }
        }
    }

    [Test]
    public async Task Should_align_a_hole_on_both_closed_axes_of_a_torus()
    {
        var torus = BrepPrimitives.CreateTorus(Frame3d.Identity, 6, 1.5);
        var (original, hole) = WithHole(torus, 0, 0, .25, .5);
        var (shifted, _) = WithHole(torus, -2, 3, .25, .5);
        var reference = BrepTessellator.TessellateAll(original, Settings());
        var mesh = BrepTessellator.TessellateAll(shifted, Settings());
        await CheckBoundary(reference, hole, euler: -1);
        await CheckBoundary(mesh, hole, euler: -1);
        var originalGeometry = HollowCylinderTests.MeasureMesh(reference);
        var shiftedGeometry = HollowCylinderTests.MeasureMesh(mesh);
        await Assert.That(shiftedGeometry.Area).IsEqualTo(originalGeometry.Area).Within(.18);
        await Assert.That(mesh.EdgeVertices.Select(edge => edge.Length).SequenceEqual(reference.EdgeVertices.Select(edge => edge.Length))).IsTrue();
    }

    [Test]
    public async Task Should_align_the_hole_after_the_sphere_chart_opens_at_the_poles()
    {
        var sphere = BrepPrimitives.CreateSphere(Frame3d.Identity, 10);
        var (record, hole) = WithHole(sphere, 0, 0, .25, .5);
        var outer = record.Loops[0];
        var meridian = outer.Trims.Single(trim => trim.Edge.HasValue && trim.IsReversed).ParameterCurve;
        record = record with { Loops = record.Loops.SetItem(0, outer with
        {
            Trims = [.. outer.Trims.Where(trim => trim.Edge.HasValue).Select(trim => trim with { ParameterCurve = meridian })],
        }) };
        record.ValidateTopology();
        var mesh = BrepTessellator.TessellateAll(record, Settings());
        await CheckBoundary(mesh, hole, euler: 1);
        var measurement = HollowCylinderTests.MeasureMesh(mesh);
        var analyticArea = 400 * Math.PI - 50 * Math.PI * Math.Sin(Math.PI / 4);
        await Assert.That(measurement.Area).IsEqualTo(analyticArea).Within(3);
        await Assert.That(mesh.Vertices.Count(point => point.Z == -10)).IsEqualTo(1);
        await Assert.That(mesh.Vertices.Count(point => point.Z == 10)).IsEqualTo(1);
    }

    private static async Task CheckBoundary(BrepMesh mesh, int hole, int euler, bool hasOpenRims = false)
    {
        var measures = HollowCylinderTests.MeasureMesh(mesh);
        await Assert.That(measures.InvalidEdges).IsEqualTo(0);
        await Assert.That(measures.Euler).IsEqualTo(euler);
        var open = mesh.EdgeVertices.Skip(hole).Sum(edge => edge.Length - 1);
        if (hasOpenRims)
            open += mesh.EdgeVertices.Take(hole).Where(edge => edge[0] == edge[^1]).Sum(edge => edge.Length - 1);
        await Assert.That(measures.OpenEdges).IsEqualTo(open);
        foreach (var edge in mesh.EdgeVertices.Skip(hole))
        {
            for (var i = 1; i < edge.Length; i++)
            {
                var (a, b) = (edge[i - 1], edge[i]);
                await Assert.That(mesh.Triangles.Count(t => Contains(t, a) && Contains(t, b))).IsEqualTo(1);
            }
        }

        static bool Contains(MeshTriangle t, int vertex) => t.A == vertex || t.B == vertex || t.C == vertex;
    }

    private static (BrepRecord Record, int HoleEdge) WithHole(Brep body, int shiftU, int shiftV, double vStart, double vEnd)
    {
        var source = BrepConverter.ToRecord(body);
        var faceIndex = Array.FindIndex(source.Faces.ToArray(), face => face.SurfaceLabel is CylinderSurfaceRecord or TorusSurfaceRecord or SphereSurfaceRecord);
        var face = source.Faces[faceIndex];
        var surface = body.GetFace(new(faceIndex)).Surface;
        var u0 = double.Lerp(surface.DomainU.Start, surface.DomainU.End, .25);
        var u1 = double.Lerp(surface.DomainU.Start, surface.DomainU.End, .5);
        var v0 = double.Lerp(surface.DomainV.Start, surface.DomainV.End, vStart);
        var v1 = double.Lerp(surface.DomainV.Start, surface.DomainV.End, vEnd);
        Point2d[] corners = [new(u0, v0), new(u0, v1), new(u1, v1), new(u1, v0)];
        var vertex = source.Vertices.Length;
        var first = source.Edges.Length;
        BSplineCurve[] sides = [surface.CreateIsoCurveAtU(u0, new(v0, v1)), surface.CreateIsoCurveAtV(v1, new(u0, u1)),
            surface.CreateIsoCurveAtU(u1, new(v0, v1)), surface.CreateIsoCurveAtV(v0, new(u0, u1))];
        var copyU = shiftU * (surface.DomainU.End - surface.DomainU.Start);
        var copyV = shiftV * (surface.DomainV.End - surface.DomainV.Start);
        var loops = face.Loops.Select(i => source.Loops[i]).ToArray();
        var record = source with
        {
            Vertices = [.. source.Vertices, .. corners.Select(p => new VertexRecord(At(surface.Evaluate(p.X, p.Y)), null))],
            Edges = [.. source.Edges, Edge(0, 0, 1), Edge(1, 1, 2), Edge(2, 3, 2), Edge(3, 0, 3)],
            Loops = [.. loops, new([Trim(0, 0, 1), Trim(1, 1, 2), Trim(2, 3, 2, true), Trim(3, 0, 3, true)])],
            Faces = [face with { Loops = [.. Enumerable.Range(0, loops.Length + 1)] }],
            Shells = [new([new(0, false)], [])], Regions = [new(true, false, [new(0, false)])],
        };
        record.ValidateTopology();
        return (record, first);

        EdgeRecord Edge(int i, int a, int b)
        {
            var curve = sides[i];
            return new(new SplineCurveRecord(curve.Degree, [.. curve.ControlPoints.ToArray().Select(At)], [.. curve.Knots], [.. curve.Weights]),
                curve.DomainStart, curve.DomainEnd, vertex + a, vertex + b, false, null);
        }

        TrimRecord Trim(int i, int a, int b, bool reversed = false) => new(first + i, null, reversed,
            new SplineCurve2dRecord(1, [Shift(corners[a]), Shift(corners[b])],
                [sides[i].DomainStart, sides[i].DomainStart, sides[i].DomainEnd, sides[i].DomainEnd]));

        Coordinate2 Shift(Point2d p) => new(p.X + copyU, p.Y + copyV);
        static Coordinate3 At(Point3d p) => new(p.X, p.Y, p.Z);
    }

    private static BrepTessellationOptions Settings() => new(.02, maximumEdgeLength: 1.25)
    {
        MinimumTriangleAngleRadians = 4 * Math.PI / 180,
    };
}
