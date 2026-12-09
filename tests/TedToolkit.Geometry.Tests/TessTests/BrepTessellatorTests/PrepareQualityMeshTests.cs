// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays spec.rs::mesh evaluation and welding, with the box capture and
// solidcore-tess/src/mesher/mesh_tests.rs::a_plate_a_ball_sinks_into_has_no_needles_on_the_mesh_path.

using System.IO.Compression;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class PrepareQualityMeshTests
{
    /// <summary>Evaluates distinct normals on three source faces at one welded corner of the quality box mesh.</summary>
    [Test]
    public async Task Should_keep_the_quality_box_indices_and_its_three_normals_at_a_corner()
    {
        var body = BrepPrimitives.CreateBox(Frame3d.Identity, 8, 6, 4);
        var record = BrepConverter.ToRecordWithRadialUses(body);
        var mesh = await CheckPreparedMesh(record, new(.01), Math.Sqrt(116));
        var native = (await SolidCoreReference.ReadObservations(
            "geometric_queries", "TEDTOOLKIT_GEOMETRIC_QUERIES_REFERENCE"))["quality-mesh-default"];
        await Assert.That(mesh.GetSurfaceArea()).IsEqualTo(native[3]).Within(1e-10);
        await Assert.That(mesh.GetSignedVolume()).IsEqualTo(native[4]).Within(1e-10);

        var corner = mesh.Vertices.IndexOf(new Coordinate3(0, 0, 0));
        await Assert.That(corner).IsGreaterThanOrEqualTo(0);
        var normals = NormalsAt(mesh, corner).Select(item => item.Normal).ToHashSet();
        await Assert.That(normals.SetEquals([new(-1, 0, 0), new(0, -1, 0), new(0, 0, -1)])).IsTrue();
    }

    /// <summary>Keeps both analytic normals at the ball and plate rim while preserving the closed quality mesh.</summary>
    [Test]
    public async Task Should_keep_the_sphere_and_plate_normals_on_the_same_rim_index()
    {
        const double centerHeight = 19.9;
        const double radius = 20;
        var plate = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(-30, -30, -10)), 60, 60, 10);
        var sphere = BrepPrimitives.CreateSphere(Frame3d.Identity.Translate(new(0, 0, centerHeight)), radius);
        var record = BrepOperations.Boolean(BrepConverter.ToRecordWithRadialUses(plate),
            BrepConverter.ToRecordWithRadialUses(sphere), BrepBooleanOperation.Union);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();

        var size = Math.Sqrt(2 * 60 * 60 + 49.9 * 49.9);
        var mesh = await CheckPreparedMesh(record, new(MeshTolerance.ForExportSize(size).Chord), size);
        var sphereFace = Enumerable.Range(0, body.Faces.Length).Single(index => body.GetFace(new(index)).Plane is null);
        var rim = mesh.GetFaceEdges(sphereFace).Single(edge => mesh.EdgeFaces[edge].Length == 2);
        var plateFace = mesh.EdgeFaces[rim].Single(face => face != sphereFace);
        var vertex = mesh.EdgeVertices[rim][0];
        var point = mesh.Vertices[vertex];
        var expectedSphereNormal = new Vector3d(point.X / radius, point.Y / radius, (point.Z - centerHeight) / radius);
        var rimNormals = NormalsAt(mesh, vertex).ToLookup(item => item.Face, item => item.Normal);

        await Assert.That(Math.Abs(point.Z)).IsLessThan(1e-9);
        await Assert.That(rimNormals[sphereFace].Any()).IsTrue();
        await Assert.That(rimNormals[plateFace].Any()).IsTrue();
        await Assert.That(rimNormals[sphereFace].All(normal => normal.Subtract(expectedSphereNormal).Length < 1e-8)).IsTrue();
        await Assert.That(rimNormals[plateFace].All(normal => normal == new Vector3d(0, 0, 1))).IsTrue();
        await Assert.That(SurfaceTriangleShapingTests.Quality(mesh, plateFace).MinimumAngle).IsGreaterThanOrEqualTo(Math.PI / 9);
        await Assert.That(SurfaceTriangleShapingTests.Quality(mesh).MinimumAngle).IsGreaterThanOrEqualTo(Math.PI / 9);
    }

    /// <summary>Keeps direct and prepared rig-join meshes equal, with the requested end-wall angles and the crescent's sharp corners.</summary>
    [Test]
    public async Task Should_reach_the_requested_angle_on_the_rig_join_end_walls()
    {
        // solidcore-tess/src/mesher/mesh_tests.rs::a_sliver_narrower_than_the_chord_is_not_split_without_end_on_the_mesh_path
        using var file = File.OpenRead(Path.Combine(AppContext.BaseDirectory, "Reference", "rig_join_cap_touching_lips_base.json.gz"));
        using var zip = new GZipStream(file, CompressionMode.Decompress);
        using var json = JsonDocument.Parse(zip);
        var record = BrepConverter.FromSolidCoreRecord(json.RootElement);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        var points = body.Vertices.ToArray().Select(vertex => vertex.Point).ToList();
        foreach (var edge in body.Edges)
            for (var i = 1; i < 4; i++)
                points.Add(edge.Curve.Evaluate(edge.Interval.Evaluate(i / 4d)));
        var diagonal = new Vector3d(points.Max(p => p.X) - points.Min(p => p.X),
            points.Max(p => p.Y) - points.Min(p => p.Y), points.Max(p => p.Z) - points.Min(p => p.Z));
        var specification = new BrepMeshSpecification(MeshTolerance.ForExportSize(diagonal.Length).Chord);

        var mesh = await CheckPreparedMesh(record, specification, diagonal.Length);

        await Assert.That(mesh.GetFacesWithTriangles(22).All(covered => covered)).IsTrue();
        await Assert.That(mesh.IsManifoldSolid()).IsTrue();
        await Assert.That(mesh.EdgeVertices.Max(edge => edge.Length)).IsLessThan(2_000);

        var sides = new Dictionary<(int A, int B), List<(int Face, bool Forward)>>();
        foreach (var triangle in mesh.Triangles)
        {
            Add(triangle.A, triangle.B, triangle.Face);
            Add(triangle.B, triangle.C, triangle.Face);
            Add(triangle.C, triangle.A, triangle.Face);
        }
        await Assert.That(Enumerable.Range(0, record.Edges.Length).All(SharedInBothDirections)).IsTrue();
        await Assert.That(mesh.FaceShapingLimits
            .Where(limit => (limit.Reason & FaceShapingLimitReason.BoundaryCorner) != 0)
            .Select(limit => limit.Face).SequenceEqual([9, 10, 16])).IsTrue();
        foreach (var face in new[] { 11, 17 })
        {
            var (minimumAngle, _) = SurfaceTriangleShapingTests.Quality(mesh, face);
            await Assert.That(minimumAngle).IsGreaterThanOrEqualTo(specification.MinimumAngleRadians - 1e-10)
                .Because($"The true model-space angles of end wall {face} reach the requested minimum.");
            await Assert.That(mesh.FaceShapingLimits.Any(limit => limit.Face == face)).IsFalse();
        }

        bool SharedInBothDirections(int edge)
        {
            var owners = record.Edges[edge].Uses!.Value.Select(use => use.Face).Distinct().Order().ToArray();
            var samples = mesh.EdgeVertices[edge];
            return owners.Length == 2 && samples.Length >= 2 && Enumerable.Range(1, samples.Length - 1).All(i =>
                sides.TryGetValue(Key(samples[i - 1], samples[i]), out var uses) && uses is [var first, var second] &&
                first.Forward != second.Forward && Math.Min(first.Face, second.Face) == owners[0] &&
                Math.Max(first.Face, second.Face) == owners[1]);
        }

        void Add(int a, int b, int face)
        {
            var key = Key(a, b);
            if (!sides.TryGetValue(key, out var uses))
                sides.Add(key, uses = []);
            uses.Add((face, a < b));
        }

        static (int, int) Key(int a, int b) => (Math.Min(a, b), Math.Max(a, b));
    }

    /// <summary>Keeps both sides of the annular slit and fills exactly the two sampled ring polygons.</summary>
    [Test]
    public async Task Should_follow_the_boundary_of_the_native_annulus_with_a_slit()
    {
        // solidcore-tess/src/mesher/mesh_tests.rs::a_ring_bounded_by_a_slit_loop_follows_its_boundary_on_the_mesh_path
        // Pinned gzip SHA-256: 8F2765A3D366B094643625BF51534B68BE4B3F5191664BD4B4AF8C7D74CCDF7A.
        using var file = File.OpenRead(Path.Combine(AppContext.BaseDirectory, "Reference", "rig_ruled_cylinder_rim_flat_ring.json.gz"));
        using var zip = new GZipStream(file, CompressionMode.Decompress);
        using var json = JsonDocument.Parse(zip);
        var record = BrepConverter.FromSolidCoreRecord(json.RootElement);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That((record.Faces.Length, record.Edges.Length, record.Vertices.Length)).IsEqualTo((1, 3, 2));
        var trims = record.Loops.Single().Trims;
        await Assert.That(trims.Select(trim => (trim.Edge.GetValueOrDefault(-1), trim.IsReversed))
            .SequenceEqual([(0, false), (1, false), (2, true), (1, true)])).IsTrue();

        // The reference sizes the sheet using its vertices and the three interior quarter stations of each edge.
        var points = body.Vertices.ToArray().Select(vertex => vertex.Point).ToList();
        foreach (var edge in body.Edges)
            for (var i = 1; i < 4; i++)
                points.Add(edge.Curve.Evaluate(edge.Interval.Evaluate(i / 4d)));
        var size = new Vector3d(points.Max(p => p.X) - points.Min(p => p.X), points.Max(p => p.Y) - points.Min(p => p.Y),
            points.Max(p => p.Z) - points.Min(p => p.Z)).Length;
        var mesh = await CheckPreparedMesh(record, new(MeshTolerance.ForExportSize(size).Chord), size, requireClosed: false);
        var sideUses = new Dictionary<(int A, int B), (int Count, int Balance)>();
        foreach (var triangle in mesh.Triangles)
        {
            Add(triangle.A, triangle.B);
            Add(triangle.B, triangle.C);
            Add(triangle.C, triangle.A);
        }

        const double boundaryTolerance = 15e-9;
        var inner = mesh.EdgeVertices[0];
        var outer = mesh.EdgeVertices[2];
        var slit = mesh.EdgeVertices[1];
        await Assert.That(inner.Length > 2 && inner[0] == inner[^1]).IsTrue();
        await Assert.That(outer.Length > 2 && outer[0] == outer[^1]).IsTrue();
        await Assert.That(inner.All(index => Math.Abs(Radius(index) - 10) <= boundaryTolerance)).IsTrue();
        await Assert.That(outer.All(index => Math.Abs(Radius(index) - 15) <= boundaryTolerance)).IsTrue();
        await Assert.That(mesh.Vertices.All(vertex => Math.Abs(vertex.Z - 10) <= boundaryTolerance)).IsTrue();
        var rings = Segments(inner).Concat(Segments(outer)).ToHashSet();
        var open = sideUses.Where(item => item.Value.Count == 1).Select(item => item.Key).ToHashSet();
        await Assert.That(open.SetEquals(rings)).IsTrue();
        await Assert.That(sideUses.Values.All(use => use is (1, _) or (2, 0))).IsTrue();

        var slitEdge = body.GetEdge(new(1));
        if (slitEdge.StartVertex is not { } start || slitEdge.EndVertex is not { } end)
            throw new InvalidOperationException("The archived slit is missing an endpoint.");
        var slitStart = body.GetVertex(start).Point;
        var along = body.GetVertex(end).Point.OffsetFrom(slitStart);
        var slitSegments = Segments(slit).ToArray();
        await Assert.That(slitSegments.Length >= 1).IsTrue();
        await Assert.That(slit.All(OnSlit)).IsTrue();
        var geometricSlit = sideUses.Keys.Where(side => OnSlit(side.A) && OnSlit(side.B)).ToHashSet();
        await Assert.That(geometricSlit.Count == slitSegments.Length && geometricSlit.SetEquals(slitSegments)).IsTrue();
        await Assert.That(slitSegments.All(side => sideUses.GetValueOrDefault(side) == (2, 0))).IsTrue();
        var slitLength = slitSegments.Sum(side => Position(side.A).OffsetFrom(Position(side.B)).Length);
        await Assert.That(slitLength).IsEqualTo(5d).Within(boundaryTolerance);

        var polygonArea = PolygonArea(outer) - PolygonArea(inner);
        await Assert.That(mesh.GetSurfaceArea()).IsEqualTo(polygonArea).Within(125 * Math.PI * 1e-9);

        Point3d Position(int i) => new(mesh.Vertices[i].X, mesh.Vertices[i].Y, mesh.Vertices[i].Z);

        double Radius(int i) => double.Hypot(mesh.Vertices[i].X, mesh.Vertices[i].Y);

        bool OnSlit(int i)
        {
            var offset = Position(i).OffsetFrom(slitStart);
            var fraction = offset.Dot(along) / along.LengthSquared;
            return fraction is >= -1e-12 and <= 1 + 1e-12 && offset.Cross(along).Length / along.Length <= boundaryTolerance;
        }

        double PolygonArea(IEnumerable<int> stations) => Math.Abs(stations.Zip(stations.Skip(1)).Sum(pair =>
        {
            var a = mesh.Vertices[pair.First];
            var b = mesh.Vertices[pair.Second];
            return a.X * b.Y - a.Y * b.X;
        })) / 2;

        void Add(int a, int b)
        {
            var key = Side(a, b);
            var use = sideUses.GetValueOrDefault(key);
            sideUses[key] = (use.Count + 1, use.Balance + (a < b ? 1 : -1));
        }

        static IEnumerable<(int A, int B)> Segments(IEnumerable<int> stations) =>
            stations.Zip(stations.Skip(1)).Select(pair => Side(pair.First, pair.Second));

        static (int A, int B) Side(int a, int b) => a < b ? (a, b) : (b, a);
    }

    private static async Task<BrepMesh> CheckPreparedMesh(BrepRecord record, BrepMeshSpecification specification, double size,
        bool requireClosed = true)
    {
        var direct = BrepTessellator.CreateMesh(record, specification, size);
        var plan = BrepTessellator.PrepareQualityMesh(record, specification, size);
        var prepared = plan.Evaluate();

        await Assert.That(direct.CornerNormals.IsEmpty).IsTrue();
        await Assert.That(prepared.Vertices.SequenceEqual(direct.Vertices)).IsTrue();
        await Assert.That(prepared.Triangles.SequenceEqual(direct.Triangles)).IsTrue();
        await Assert.That(prepared.EdgeVertices.Length).IsEqualTo(direct.EdgeVertices.Length);
        await Assert.That(prepared.EdgeVertices.Zip(direct.EdgeVertices).All(pair => pair.First.SequenceEqual(pair.Second))).IsTrue();
        await Assert.That(prepared.EdgeSamplingLimits.SequenceEqual(direct.EdgeSamplingLimits)).IsTrue();
        await Assert.That(prepared.FaceRefinementLimits.SequenceEqual(direct.FaceRefinementLimits)).IsTrue();
        await Assert.That(prepared.FaceShapingLimits.SequenceEqual(direct.FaceShapingLimits)).IsTrue();
        await Assert.That(plan.GetFacesWithTriangles().All(covered => covered)).IsTrue();
        await Assert.That(prepared.UnmeshedFaces.IsEmpty).IsTrue();
        await Assert.That(prepared.UnsampledEdges.IsEmpty).IsTrue();
        var measures = HollowCylinderTests.MeasureMesh(prepared);
        if (requireClosed)
            await Assert.That(measures.OpenEdges).IsEqualTo(0);
        await Assert.That(measures.InvalidEdges).IsEqualTo(0);

        await Assert.That(prepared.CornerNormals.Length).IsEqualTo(prepared.Triangles.Length);
        await Assert.That(HasOutwardUnitNormals(prepared)).IsTrue();
        var repeated = plan.Evaluate();
        await Assert.That(repeated.Vertices.SequenceEqual(prepared.Vertices)).IsTrue();
        await Assert.That(repeated.CornerNormals.SequenceEqual(prepared.CornerNormals)).IsTrue();
        return prepared;
    }

    private static IEnumerable<(int Face, Vector3d Normal)> NormalsAt(BrepMesh mesh, int vertex)
    {
        for (var i = 0; i < mesh.Triangles.Length; i++)
        {
            var triangle = mesh.Triangles[i];
            var normals = mesh.CornerNormals[i];
            var normal = vertex == triangle.A ? normals.A : vertex == triangle.B ? normals.B : vertex == triangle.C ? normals.C : null;
            if (normal is { } direction)
                yield return (triangle.Face, direction);
        }
    }

    private static bool HasOutwardUnitNormals(BrepMesh mesh)
    {
        for (var i = 0; i < mesh.Triangles.Length; i++)
        {
            if (mesh.CornerNormals[i] is not { A: { } nA, B: { } nB, C: { } nC } ||
                !IsUnit(nA) || !IsUnit(nB) || !IsUnit(nC))
                return false;
            var triangle = mesh.Triangles[i];
            var a = Position(triangle.A);
            var cross = Position(triangle.B).OffsetFrom(a).Cross(Position(triangle.C).OffsetFrom(a));
            if (!(cross.Dot(new(nA.X + nB.X + nC.X, nA.Y + nB.Y + nC.Y, nA.Z + nB.Z + nC.Z)) > 0))
                return false;
        }
        return true;

        static bool IsUnit(Vector3d direction) => Math.Abs(direction.Length - 1) <= 1e-12;

        Point3d Position(int index)
        {
            var point = mesh.Vertices[index];
            return new(point.X, point.Y, point.Z);
        }
    }
}
