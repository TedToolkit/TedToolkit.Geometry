namespace TedToolkit.Geometry.Tests;

internal sealed class FindVertexTests
{
    /// <summary>Matches the pinned search for eligibility, the larger tolerance, closest candidates, ties, and declared contact.</summary>
    [Test]
    public async Task Should_match_the_native_capture_and_coincidence_rules()
    {
        var manager = new ProtoTopologyManager(.001);
        var first = manager.AddVertex(default, 1e-5);
        ProtoVertexId? Find(double x) => manager.FindVertex(new(x, 0, 0), 1e-5);
        var narrow = new[] { Find(.9e-5) == first, Find(1.5e-5).HasValue };
        manager.AddDefinition(first, new(default, 2e-5));
        var wide = new[] { Find(1.5e-5) == first, Find(2.1e-5).HasValue };
        var second = manager.AddVertex(new(4e-5, 0, 0), 2e-5);
        var ties = new[] { Find(2e-5) == first, Find(3e-5) == second };
        manager.SetDeclaredContacts([ContactRegion3d.FromPoint(default, .002)]);
        var declared = new[] { Find(3e-4).HasValue, Find(.0015).HasValue };

        var expected = (await CurvatureSampleReference.Read())["proto-vertex-lookup"];
        var actual = narrow.Concat(wide).Concat(ties).Concat(declared).ToArray();
        for (var i = 0; i < actual.Length; i++)
            await Assert.That(actual[i]).IsEqualTo(expected[i] == 1);
    }

    /// <summary>Uses a stored vertex's tolerance when it extends beyond the manager's capture radius.</summary>
    [Test]
    public async Task Should_capture_a_larger_vertex_tolerance()
    {
        var manager = new ProtoTopologyManager(.0001);
        var wide = manager.AddVertex(default, .001);
        await Assert.That(manager.FindVertex(new(.0005, 0, 0), 1e-5)).IsEqualTo(wide);
        await Assert.That(manager.FindVertex(new(.0011, 0, 0), 1e-5)).IsNull();
    }
}
