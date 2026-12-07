using System.Collections.Immutable;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class PolygonBrepTests
{
    /// <summary>Verifies the copied native topology and both directions of incidence at a vertex.</summary>
    [Test]
    [Arguments("paired")]
    [Arguments("radial")]
    public async Task Should_copy_directed_loops_radials_vertex_incidence_and_region_membership(string name)
    {
        var source = name == "paired" ? PairedTriangles() : ThreeRadials();
        var copy = source.Copy();
        var expected = (await CurvatureSampleReference.Read())[$"polygon-topology-{name}"];
        await Assert.That(ReferenceEquals(source, copy)).IsFalse();
        await Assert.That(Topology(source).SequenceEqual(Topology(copy))).IsTrue();
        var copied = Topology(copy);
        await Assert.That(copied.Length).IsEqualTo(expected.Length);
        for (var i = 0; i < copied.Length; i++)
            await Assert.That(copied[i]).IsEqualTo(expected[i]).Because($"topology field {i}");

        var firstLoop = copy.GetLoopEdgeUses(0, 0).ToArray();
        await Assert.That(firstLoop.Length).IsEqualTo(3);
        var shared = firstLoop[1];
        var ring = copy.GetRadialEdgeUses(shared.Edge).ToArray();
        // The capture sorts outgoing membership. Native vertex insertion makes the last use the head.
        int[] expectedIncident = name == "radial" ? [6, 8, 3, 5, 1, 0] : [3, 5, 1, 0];
        var incident = copy.GetIncidentEdgeUses(1);
        await Assert.That(incident.SequenceEqual(expectedIncident)).IsTrue();
        await Assert.That(source.GetIncidentEdgeUses(1).SequenceEqual(expectedIncident)).IsTrue();
        await Assert.That(incident.Count(index => copy.EdgeUses[index].Edge == shared.Edge)).IsEqualTo(ring.Length);
        for (var i = 0; i < incident.Length; i += 2)
        {
            var outgoing = copy.EdgeUses[incident[i]];
            var incoming = copy.EdgeUses[incident[i + 1]];
            await Assert.That(outgoing.StartVertex).IsEqualTo(1);
            await Assert.That(incoming.EndVertex).IsEqualTo(1);
            await Assert.That(outgoing.PreviousInLoop).IsEqualTo(incident[i + 1]);
        }
        if (name == "radial")
        {
            await Assert.That(ring.SequenceEqual([1, 6, 5])).IsTrue();
            await Assert.That(shared.NextRadial).IsEqualTo(6);
            await Assert.That(shared.PreviousRadial).IsEqualTo(5);
            await Assert.That(copy.GetRegionShells(1).Length).IsEqualTo(0);
            await Assert.That(copy.GetOutgoingEdgeUses(8).Length).IsEqualTo(0);
            await Assert.That(copy.GetIncidentEdgeUses(8).IsEmpty).IsTrue();
        }
        else
        {
            await Assert.That(ring.SequenceEqual([1, 5])).IsTrue();
            await Assert.That(shared.NextRadial).IsEqualTo(5);
        }
        await Assert.That(copy.GetEdgeBounds(shared.Edge)).IsEqualTo(new Bounds3d(default(Point3d), new(1, 1, 0)));
    }

    [Test]
    public async Task Should_use_polygon_holes_and_winding_when_triangulating_a_closed_prism()
    {
        var source = HoledPrism();
        var native = (await CurvatureSampleReference.Read())["polygon-topology-holed-prism"];
        await Assert.That(source.IsManifoldSolid).IsEqualTo(native[0] == 1);
        var top = source.GetFaceGeometry(1);
        await Assert.That(top.Plane.Normal.Subtract(new(native[1], native[2], native[3])).Length).IsLessThan(1e-12);
        await Assert.That(native[4]).IsEqualTo(0).Within(1e-12);
        var bounds = source.GetBounds();
        await Assert.That(bounds.Min.OffsetFrom(new(native[5], native[6], native[7])).Length).IsLessThan(1e-10);
        await Assert.That(bounds.Max.OffsetFrom(new(native[8], native[9], native[10])).Length).IsLessThan(1e-10);
        Point3d[] samples = [new(1, 2, 2), new(3, 2, 2), new(2, 2, 2), new(7, 2, 2)];
        for (var i = 0; i < samples.Length; i++)
            await Assert.That(top.Contains(samples[i])).IsEqualTo(native[24 + i] == 1);

        var mesh = source.ToTriangleMesh();
        await Assert.That(mesh.IsManifoldSolid()).IsTrue();
        await Assert.That(mesh.Vertices.Length).IsEqualTo(source.Vertices.Length);
        await Assert.That(mesh.EdgeVertices.Length).IsEqualTo(source.Edges.Length);
        for (var i = 0; i < source.Edges.Length; i++)
        {
            var edge = source.Edges[i];
            await Assert.That(mesh.EdgeVertices[i].SequenceEqual([edge.FirstVertex, edge.SecondVertex])).IsTrue();
        }
        await Assert.That(mesh.GetSignedVolume()).IsEqualTo(native[11]).Within(1e-10);
        await Assert.That(mesh.TryGetMassProperties(1.5, default, out var mass)).IsTrue();
        double[] actual = [mass.SurfaceArea, mass.Volume, mass.Mass, mass.Centroid.X, mass.Centroid.Y, mass.Centroid.Z,
            mass.MomentsOfInertia.X, mass.MomentsOfInertia.Y, mass.MomentsOfInertia.Z,
            mass.ProductsOfInertia.X, mass.ProductsOfInertia.Y, mass.ProductsOfInertia.Z];
        for (var i = 0; i < actual.Length; i++)
            await Assert.That(actual[i]).IsEqualTo(native[12 + i]).Within(2e-9);
        await Assert.That(mass.SurfaceArea).IsEqualTo(96).Within(1e-12);
        await Assert.That(mass.Volume).IsEqualTo(40).Within(1e-12);
        await Assert.That(mesh.Triangles.Count(triangle => triangle.Face == 27)).IsEqualTo(8);
    }

    [Test]
    public async Task Should_preserve_triangle_indices_and_source_faces_without_welding_equal_coordinates()
    {
        var mesh = new BrepMesh([new(0, 0, 0), new(1, 0, 0), new(0, 1, 0), new(0, 0, 0), new(1, 0, 0), new(0, 1, 0)],
            [new(0, 1, 2, 91), new(3, 4, 5, 92)], []);
        var polygons = PolygonBrep.FromTriangleMesh(mesh);
        await Assert.That(polygons.Edges.Length).IsEqualTo(6);
        await Assert.That(polygons.EdgeUses.All(use => use.NextRadial is null)).IsTrue();
        var result = polygons.ToTriangleMesh();
        await Assert.That(result.Vertices.SequenceEqual(mesh.Vertices)).IsTrue();
        await Assert.That(result.Triangles.SequenceEqual(mesh.Triangles)).IsTrue();
    }

    /// <summary>Verifies construction and incidence queries reject missing topology indices.</summary>
    [Test]
    public async Task Should_reject_invalid_face_and_radial_indices()
    {
        var source = ThreeRadials();
        Action repeated = () => _ = new PolygonBrep(source.Vertices, source.Faces, 3, [0, 0, 2], [[1, 6, 6]]);
        Action foreign = () => _ = new PolygonBrep(source.Vertices, source.Faces, 3, [0, 0, 2], [[1, 6, 7]]);
        Action region = () => _ = new PolygonBrep(source.Vertices, source.Faces, 2, [0, 0, 2]);
        Action vertex = () => _ = new PolygonBrep(source.Vertices, [new([[0, 1, 30]])]);
        await Assert.That(repeated).Throws<ArgumentException>();
        await Assert.That(foreign).Throws<ArgumentException>();
        await Assert.That(region).Throws<ArgumentException>();
        await Assert.That(vertex).Throws<ArgumentException>();
        await Assert.That(() => source.GetIncidentEdgeUses(-1)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => source.GetIncidentEdgeUses(source.Vertices.Length)).Throws<ArgumentOutOfRangeException>();
    }

    private static double[] Topology(PolygonBrep body)
    {
        var row = new List<double> { body.Vertices.Length, body.Faces.Length, body.EdgeUses.Length,
            body.RegionCount, body.ShellRegions.Length, body.IsManifoldSolid ? 1 : 0 };
        for (var i = 0; i < body.RegionCount; i++)
            Append(body.GetRegionShells(i));
        for (var i = 0; i < body.ShellRegions.Length; i++)
            Append(body.GetShellFaces(i));
        for (var i = 0; i < body.Vertices.Length; i++)
        {
            var vertex = body.Vertices[i];
            row.AddRange([vertex.X, vertex.Y, vertex.Z]);
            Append(body.GetOutgoingEdgeUses(i));
        }
        foreach (var use in body.EdgeUses)
            row.AddRange([use.Face, use.Loop, use.StartVertex, use.EndVertex, use.NextInLoop, use.PreviousInLoop,
                use.NextRadial ?? -1, use.PreviousRadial ?? -1]);
        return row.ToArray();

        void Append(ReadOnlySpan<int> indices)
        {
            row.Add(indices.Length);
            foreach (var index in indices)
                row.Add(index);
        }
    }

    private static PolygonBrep PairedTriangles() => new(
        [new(0, 0, 0), new(1, 0, 0), new(0, 1, 0), new(1, 1, 0)],
        [new([[0, 1, 2]]), new([[1, 3, 2]])]);

    private static PolygonBrep ThreeRadials() => new(
        [new(0, 0, 0), new(1, 0, 0), new(0, 1, 0), new(1, 1, 0), new(.5, .5, 1),
            new(8, 8, 2), new(9, 8, 2), new(8, 9, 2), new(10, 10, 3)],
        [new([[0, 1, 2]]), new([[1, 3, 2]]), new([[1, 2, 4]], Shell: 1), new([[5, 6, 7]], Shell: 2)],
        regionCount: 3, shellRegions: [0, 0, 2], radialOrders: [[1, 6, 5]]);

    internal static PolygonBrep HoledPrism()
    {
        Point2d[] footprint = [new(0, 0), new(6, 0), new(6, 4), new(0, 4), new(2, 1), new(4, 1), new(4, 3), new(2, 3)];
        var vertices = new[] { 0d, 2d }.SelectMany(height => footprint.Select(uv => new Point3d(uv.X, uv.Y, height)))
            .ToImmutableArray();
        return new(vertices,
            [new([[0, 3, 2, 1], [4, 5, 6, 7]]), new([[8, 9, 10, 11], [12, 15, 14, 13]], SourceFace: 27),
                new([[0, 1, 9, 8]]), new([[1, 2, 10, 9]]), new([[2, 3, 11, 10]]), new([[3, 0, 8, 11]]),
                new([[5, 4, 12, 13]]), new([[6, 5, 13, 14]]), new([[7, 6, 14, 15]]), new([[4, 7, 15, 12]])]);
    }
}
