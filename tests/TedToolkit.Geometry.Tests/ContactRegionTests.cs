namespace TedToolkit.Geometry.Tests;

internal sealed class ContactRegionTests
{
    /// <summary>Matches the pinned Rust coincidence decisions in both orders.</summary>
    [Test]
    [Arguments("separated", 1.5e-5, 1e-5, 1e-5)]
    [Arguments("within", .9e-5, 1e-5, 1e-5)]
    [Arguments("larger", 2.5e-5, 1e-5, 3e-5)]
    [Arguments("beyond-larger", 3.1e-5, 1e-5, 3e-5)]
    [Arguments("floor", .9e-5, 1e-7, 1e-7)]
    [Arguments("beyond-floor", 1.1e-5, 1e-7, 1e-7)]
    public async Task Should_compare_parallel_regions(string name, double offset, double firstRadius, double secondRadius)
    {
        await Compare(name, Region(0, firstRadius), Region(offset, secondRadius));
    }

    /// <summary>Preserves a near-parallel crossing despite an ill-conditioned nearest-pair calculation.</summary>
    [Test]
    public async Task Should_keep_a_grazing_crossing()
    {
        var a = new ContactRegion3d(new(new(-1, 0, 0), new(1, 0, 0)), 1e-12);
        var b = new ContactRegion3d(new(new(-.5, -1e-9, 0), new(1.5, 1e-9, 0)), 1e-12);
        await Compare("grazing", a, b);
    }

    /// <summary>Checks coincidence between a spherical contact and a contact along a segment.</summary>
    [Test]
    [Arguments("ball-within", .9e-5)]
    [Arguments("ball-separated", 1.5e-5)]
    [Arguments("nan", double.NaN)]
    public async Task Should_compare_spherical_regions(string name, double offset)
    {
        await Compare(name, Region(0, 1e-5), ContactRegion3d.FromPoint(new(.3, offset, 0), 1e-5));
    }

    /// <summary>Compares the captured length, lateral radius, and contained probes with the native regions.</summary>
    [Test]
    [Arguments("capped", .002)]
    [Arguments("local", .0004)]
    [Arguments("ball", null)]
    public async Task Should_construct_a_crossing_region(string name, double? reach)
    {
        var result = ContactRegion3d.FromCrossing(new(1e-4, 0, 0), 1e-6, new(1, 0, 0), 1e-3,
            reach is { } value ? (value, 1e-7) : null);
        var native = (await CurvatureSampleReference.Read())[$"contact-crossing-{name}"];
        await Assert.That(result.Axis.Start.X).IsEqualTo(native[0]).Within(1e-16);
        await Assert.That(result.Axis.End.X).IsEqualTo(native[1]).Within(1e-16);
        await Assert.That(result.Radius).IsEqualTo(native[2]).Within(1e-16);
        await Assert.That(result.Contains(new(4.5e-4, 0, 0))).IsEqualTo(native[3] == 1);
        await Assert.That(result.Contains(new(4.5e-4, 1e-4, 0))).IsEqualTo(native[4] == 1);
        await Assert.That(result.Contains(new(-.0015, 0, 0))).IsEqualTo(native[5] == 1);
    }

    /// <summary>Matches the coordinate-relative roundoff allowance on the inclusive tolerance boundary.</summary>
    [Test]
    public async Task Should_keep_contact_and_coincidence_boundary_consistent()
    {
        var native = (await CurvatureSampleReference.Read())["contact-coincidence-rule"];
        var reach = CoincidenceTolerance.GetReach(1e-7, 3e-5, 1.5);
        await Assert.That(reach).IsEqualTo(native[0]);
        await Assert.That(CoincidenceTolerance.IsWithinCoincidence(reach, 1e-7, 3e-5, 1.5)).IsEqualTo(native[1] == 1);
        await Assert.That(CoincidenceTolerance.IsWithinCoincidence(Math.BitIncrement(reach), 1e-7, 3e-5, 1.5)).IsEqualTo(native[2] == 1);
        await Assert.That(CoincidenceTolerance.IsWithinCoincidence(0, double.NaN, 3e-5, 1.5)).IsEqualTo(native[3] == 1);
        await Assert.That(CoincidenceTolerance.IsWithinContact(Math.BitIncrement(1e-5), 1e-5, 1.5)).IsEqualTo(native[4] == 1);
        await Assert.That(CoincidenceTolerance.IsWithinContact(1e-5 + 1e-14, 1e-5, 1.5)).IsEqualTo(native[5] == 1);
    }

    private static ContactRegion3d Region(double offset, double radius) =>
        new(new(new(-.5, offset, 0), new(1.5, offset, 0)), radius);

    private static async Task Compare(string name, ContactRegion3d first, ContactRegion3d second)
    {
        var native = (await CurvatureSampleReference.Read())[$"contact-regions-{name}"];
        await Assert.That(first.MayCoincideWith(second)).IsEqualTo(native[0] == 1);
        await Assert.That(second.MayCoincideWith(first)).IsEqualTo(native[1] == 1);
    }
}
