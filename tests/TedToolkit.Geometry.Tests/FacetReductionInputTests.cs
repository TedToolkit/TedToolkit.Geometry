using System.Text.Json;

namespace TedToolkit.Geometry.Tests;

internal sealed class FacetReductionInputTests
{
    [Test]
    [Arguments("open-quad-unused-vertices")]
    [Arguments("empty-facets")]
    [Arguments("cyclic-duplicate")]
    [Arguments("opposite-duplicate")]
    [Arguments("matching-duplicate-attributes")]
    [Arguments("conflicting-duplicate-attributes")]
    [Arguments("missing-attribute")]
    [Arguments("nonfinite-attribute")]
    [Arguments("nonfinite-unused-vertex")]
    [Arguments("missing-vertex")]
    [Arguments("repeated-corner")]
    [Arguments("same-winding-edge")]
    [Arguments("three-uses-of-edge")]
    [Arguments("closed-tetrahedron")]
    [Arguments("two-shells-share-a-vertex")]
    public async Task Should_match_the_pinned_mesh_topology_before_collapses(string key)
    {
        var input = (await SolidCoreReference.ReadRecord("facet_reduction_input",
            "TEDTOOLKIT_FACET_REDUCTION_INPUT_REFERENCE", key)).Record;
        var points = input.GetProperty("points").EnumerateArray().Select(p =>
            new Point3d(Number(p[0]), Number(p[1]), Number(p[2]))).ToArray();
        var triangles = input.GetProperty("triangles").EnumerateArray().Select(t =>
            (A: t[0].GetUInt32(), B: t[1].GetUInt32(), C: t[2].GetUInt32())).ToArray();
        var sourceNormals = input.GetProperty("normals");
        var normals = sourceNormals.ValueKind == JsonValueKind.Null ? null :
            sourceNormals.EnumerateArray().Select(n => new Vector3d(Number(n[0]), Number(n[1]), Number(n[2]))).ToArray();
        var expected = input.GetProperty("result");
        var refusal = FacetMeshReductionInput.Prepare(new(points, triangles), normals, CancellationToken.None, out var topology);
        var reason = expected.TryGetProperty("reason", out var failure) ? failure.GetString() : nameof(FacetReductionRefusal.None);
        await Assert.That(refusal.ToString()).IsEqualTo(reason).Because(key);
        if (topology is null)
            return;

        var used = new SortedSet<uint>();
        var flattened = new List<uint>();
        var orderedNormals = new List<Vector3d>();
        for (var i = 0; i < triangles.Length; i++)
        {
            if (!topology.RetainedFaces[i])
                continue;
            var (a, b, c) = triangles[i];
            used.UnionWith([a, b, c]);
            flattened.AddRange([a, b, c]);
            if (normals is not null)
                orderedNormals.AddRange(normals.AsSpan(3 * i, 3).ToArray());
        }
        var nativePoints = expected.GetProperty("positions").EnumerateArray().Select(p => new Point3d(Number(p[0]), Number(p[1]), Number(p[2])));
        var map = used.Select((index, compact) => (index, compact)).ToDictionary(p => p.index, p => p.compact);
        await Assert.That(used.Select(index => points[index]).SequenceEqual(nativePoints)).IsTrue();
        await Assert.That(flattened.Select(index => map[index]).SequenceEqual(expected.GetProperty("indices").EnumerateArray().Select(i => i.GetInt32()))).IsTrue();
        await Assert.That(triangles.Length - topology.TriangleCount).IsEqualTo(expected.GetProperty("duplicates").GetInt32());
        await Assert.That(topology.IsClosed).IsEqualTo(expected.GetProperty("closed").GetBoolean());
        if (normals is not null)
        {
            var nativeNormals = expected.GetProperty("normals").EnumerateArray().Select(n => new Vector3d(Number(n[0]), Number(n[1]), Number(n[2])));
            await Assert.That(orderedNormals.SequenceEqual(nativeNormals)).IsTrue();
        }
    }

    [Test]
    public async Task Should_protect_boundary_and_normal_seams_without_protecting_scaled_normals()
    {
        Point3d[] points = [new(0, 0, 0), new(2, 0, 0), new(2, 2, 0), new(0, 2, 0), new(1, 1, 0)];
        var mesh = new FacetShellData(points, [(4, 0, 1), (4, 1, 2), (4, 2, 3), (4, 3, 0)]);
        var normals = Enumerable.Range(0, 12).Select(i => new Vector3d(0, 0, i % 2 == 0 ? 1e300 : 1e-300)).ToArray();
        await Assert.That(FacetMeshReductionInput.Prepare(mesh, normals, CancellationToken.None, out var baseTopology))
            .IsEqualTo(FacetReductionRefusal.None);
        await Assert.That(baseTopology!.ProtectedVertices.SequenceEqual(new[] { true, true, true, true, false })).IsTrue();
        normals[0] = new(0, 1, 1);
        await Assert.That(FacetMeshReductionInput.Prepare(mesh, normals, CancellationToken.None, out var seamed))
            .IsEqualTo(FacetReductionRefusal.None);
        await Assert.That(seamed!.ProtectedVertices.All(protectedVertex => protectedVertex)).IsTrue();
    }

    [Test]
    public async Task Should_score_squared_endpoint_distance_with_triangle_area_and_accumulation()
    {
        await Assert.That(FacetReductionQuadric.TryCreate(new(0, 0, 2), new(3, 0, 2), new(0, 2, 2), out var quadric)).IsTrue();
        await Assert.That(quadric.TryEvaluatePair(default, new(1, 1, 6), out var cost)).IsTrue();
        await Assert.That(cost).IsEqualTo(48d);
        await Assert.That(quadric.TryEvaluatePair(quadric, new(1, 1, 6), out var merged)).IsTrue();
        await Assert.That(merged).IsEqualTo(96d);
        await Assert.That(FacetReductionQuadric.TryCreate(default, new(1, 0, 0), new(2, 0, 0), out _)).IsFalse();
    }

    private static double Number(JsonElement value) => value.ValueKind == JsonValueKind.String ? double.NaN : value.GetDouble();
}
