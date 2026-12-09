// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Extends the pinned rig-join mesh regression with independently owned exterior wires.

using System.IO.Compression;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class QualityFreeWireRetryTests
{
    [Test]
    public async Task Should_reach_the_rig_wall_angles_while_preserving_a_free_wire_and_its_failed_peer()
    {
        // solidcore-tess/src/mesher/mesh_tests.rs::a_sliver_narrower_than_the_chord_is_not_split_without_end_on_the_mesh_path
        using var file = File.OpenRead(Path.Combine(AppContext.BaseDirectory, "Reference", "rig_join_cap_touching_lips_base.json.gz"));
        using var zip = new GZipStream(file, CompressionMode.Decompress);
        using var json = JsonDocument.Parse(zip);
        var stock = BrepConverter.FromSolidCoreRecord(json.RootElement);
        stock.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(stock, validateTopology: true);
        await Assert.That((stock.Faces.Length, stock.Edges.Length, stock.Vertices.Length)).IsEqualTo((22, 54, 34));

        var stations = body.Vertices.ToArray().Select(vertex => vertex.Point).ToList();
        foreach (var held in body.Edges)
            for (var i = 1; i < 4; i++)
                stations.Add(held.Curve.Evaluate(held.Interval.Evaluate(i / 4d)));
        var size = new Vector3d(stations.Max(p => p.X) - stations.Min(p => p.X), stations.Max(p => p.Y) - stations.Min(p => p.Y),
            stations.Max(p => p.Z) - stations.Min(p => p.Z)).Length;
        var center = Center(stations);
        // The wires have two separate sets of vertices. The symmetric station pairs preserve
        // native size::extent and each wire is within the existing exterior opening of the rig.
        const double halfLength = .125;
        var healthyStart = new Coordinate3(center.X - halfLength, center.Y, center.Z + halfLength);
        var healthyEnd = healthyStart with { X = center.X + halfLength };
        var failedFrom = healthyStart with { Z = center.Z - halfLength };
        var failedTo = healthyEnd with { Z = center.Z - halfLength };
        var wireStations = Enumerable.Range(0, 5).SelectMany(i => new Point3d[]
        {
            new(double.Lerp(healthyStart.X, healthyEnd.X, i / 4d), healthyStart.Y, healthyStart.Z),
            new(double.Lerp(failedFrom.X, failedTo.X, i / 4d), failedFrom.Y, failedFrom.Z),
        }).ToArray();
        var exterior = Enumerable.Range(0, stock.Regions.Length).Single(i => stock.Regions[i].IsExterior);
        await Assert.That(wireStations.All(point => body.ClassifyPoint(point, includeBoundary: false).Region == new BrepRegionId(exterior))).IsTrue();
        var augmented = stations.Concat(wireStations).ToArray();
        var augmentedCenter = Center(augmented);
        await Assert.That(2 * augmented.Max(point => point.OffsetFrom(augmentedCenter).Length))
            .IsEqualTo(2 * stations.Max(point => point.OffsetFrom(center).Length)).Within(1e-12);

        var wire = stock.Edges.Length;
        var failed = wire + 1;
        var firstVertex = stock.Vertices.Length;
        var wireShell = stock.Shells.Length;
        var sound = stock with
        {
            Vertices = [.. stock.Vertices, new(healthyStart, null), new(healthyEnd, null), new(failedFrom, null), new(failedTo, null)],
            Edges = [.. stock.Edges, MakeWire(healthyStart, healthyEnd, firstVertex), MakeWire(failedFrom, failedTo, firstVertex + 2)],
            Shells = [.. stock.Shells, new ShellRecord([], [wire]), new ShellRecord([], [failed])],
            Regions = stock.Regions.SetItem(exterior, stock.Regions[exterior] with
            {
                Shells = [.. stock.Regions[exterior].Shells, new(wireShell, false), new(wireShell + 1, false)],
            }),
        };
        sound.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(BrepConverter.ToKernel(sound, validateTopology: true).IsManifoldSolid).IsFalse();
        var input = sound with { Edges = sound.Edges.SetItem(failed, ReverseInterval(sound.Edges[failed])) };
        var specification = new BrepMeshSpecification(MeshTolerance.ForExportSize(size).Chord);
        var direct = BrepTessellator.CreateMesh(input, specification, size);
        var plan = BrepTessellator.PrepareQualityMesh(input, specification, size);
        var prepared = plan.Evaluate();

        await Assert.That(plan.GetFacesWithTriangles().All(covered => covered)).IsTrue();
        await Assert.That(prepared.CornerNormals.Length).IsEqualTo(prepared.Triangles.Length);
        await Assert.That(direct.CornerNormals.IsEmpty).IsTrue();
        await Assert.That(prepared.Vertices.SequenceEqual(direct.Vertices)).IsTrue();
        await Assert.That(prepared.Triangles.SequenceEqual(direct.Triangles)).IsTrue();
        await Assert.That(prepared.EdgeVertices.Zip(direct.EdgeVertices).All(pair => pair.First.SequenceEqual(pair.Second))).IsTrue();
        await Assert.That(prepared.TopologicalVertices.SequenceEqual(direct.TopologicalVertices)).IsTrue();
        await Assert.That(prepared.UnsampledEdges.SequenceEqual(direct.UnsampledEdges)).IsTrue();
        foreach (var mesh in new[] { direct, prepared })
        {
            await Assert.That(mesh.CountFacesWithTriangles()).IsEqualTo(22);
            await Assert.That(mesh.IsManifoldSolid()).IsTrue();
            await Assert.That(mesh.UnmeshedFaces.IsEmpty).IsTrue();
            await Assert.That(mesh.LenientFaces.IsEmpty).IsTrue();
            await Assert.That(mesh.EdgeVertices.Length).IsEqualTo(failed + 1);
            await Assert.That(mesh.EdgeVertices.Take(wire).Max(nodes => nodes.Length)).IsLessThan(2_000);
            await Assert.That(HasAuthoredSharedSides(mesh, stock)).IsTrue();
            await Assert.That(mesh.FaceShapingLimits.Where(limit => (limit.Reason & FaceShapingLimitReason.BoundaryCorner) != 0)
                .Select(limit => limit.Face).SequenceEqual([9, 10, 16])).IsTrue();
            foreach (var wall in new[] { 11, 17 })
            {
                await Assert.That(SurfaceTriangleShapingTests.Quality(mesh, wall).MinimumAngle)
                    .IsGreaterThanOrEqualTo(specification.MinimumAngleRadians - 1e-10);
                await Assert.That(mesh.FaceShapingLimits.Any(limit => limit.Face == wall)).IsFalse();
            }

            await Assert.That(mesh.EdgeFaces[wire].IsEmpty && mesh.EdgeFaces[failed].IsEmpty).IsTrue();
            var wireNodes = mesh.EdgeVertices[wire];
            await Assert.That(wireNodes.Length).IsEqualTo(2);
            await Assert.That(mesh.Vertices[wireNodes[0]]).IsEqualTo(healthyStart);
            await Assert.That(mesh.Vertices[wireNodes[^1]]).IsEqualTo(healthyEnd);
            await Assert.That(mesh.TopologicalVertices[firstVertex]).IsEqualTo((int?)wireNodes[0]);
            await Assert.That(mesh.TopologicalVertices[firstVertex + 1]).IsEqualTo((int?)wireNodes[^1]);
            await Assert.That(mesh.EdgeVertices[failed].IsEmpty).IsTrue();
            var omission = mesh.UnsampledEdges.Single();
            await Assert.That(omission.Edge).IsEqualTo(failed);
            await Assert.That(omission.Reason).Contains("[1, 0] must be finite and increasing");
        }

        const int shared = 37;
        var badShared = input with { Edges = input.Edges.SetItem(shared, ReverseInterval(input.Edges[shared])) };
        await Assert.That(() => BrepTessellator.CreateMesh(badShared, specification, size)).Throws<ArgumentException>();
        await Assert.That(() => BrepTessellator.PrepareQualityMesh(badShared, specification, size)).Throws<ArgumentException>();

        static Point3d Center(IEnumerable<Point3d> points) => new(points.Average(p => p.X), points.Average(p => p.Y), points.Average(p => p.Z));

        static EdgeRecord MakeWire(Coordinate3 start, Coordinate3 end, int first) =>
            new(new SegmentRecord(start, end), 0, 1, first, first + 1, false, null) { Uses = [] };

        static EdgeRecord ReverseInterval(EdgeRecord edge) => edge with { Start = edge.End, End = edge.Start };
    }

    private static bool HasAuthoredSharedSides(BrepMesh mesh, BrepRecord stock)
    {
        var sides = new Dictionary<(int, int), (int Forward, int Backward)>();
        foreach (var triangle in mesh.Triangles)
        {
            Add(triangle.A, triangle.B, triangle.Face);
            Add(triangle.B, triangle.C, triangle.Face);
            Add(triangle.C, triangle.A, triangle.Face);
        }
        for (var edge = 0; edge < stock.Edges.Length; edge++)
        {
            var owners = stock.Edges[edge].Uses!.Value.Select(use => use.Face).Distinct().Order().ToArray();
            var nodes = mesh.EdgeVertices[edge];
            if (owners.Length != 2 || nodes.Length < 2)
                return false;
            for (var i = 1; i < nodes.Length; i++)
            {
                if (!sides.TryGetValue(Key(nodes[i - 1], nodes[i]), out var pair) ||
                    Math.Min(pair.Forward, pair.Backward) != owners[0] || Math.Max(pair.Forward, pair.Backward) != owners[1])
                    return false;
            }
        }
        return true;

        void Add(int a, int b, int face)
        {
            var key = Key(a, b);
            var pair = sides.GetValueOrDefault(key, (Forward: -1, Backward: -1));
            sides[key] = a < b ? (face, pair.Backward) : (pair.Forward, face);
        }

        static (int, int) Key(int a, int b) => (Math.Min(a, b), Math.Max(a, b));
    }
}
