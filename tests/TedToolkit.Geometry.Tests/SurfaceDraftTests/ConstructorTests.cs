namespace TedToolkit.Geometry.Tests.SurfaceDraftTests;

internal sealed class ConstructorTests
{
    /// <summary>Normalizes directions while preserving the origin and signed angle.</summary>
    [Test]
    public async Task Should_preserve_the_origin_and_angle_when_normalizing_directions()
    {
        var origin = new Point3d(1, 2, 3);
        var draft = new SurfaceDraft(new(origin, new(0, 0, 3)), new(0, 0, 2), -.125);
        await Assert.That(draft.NeutralPlane).IsEqualTo(new Plane3d(origin, new(0, 0, 1)));
        await Assert.That(draft.PullDirection).IsEqualTo(new Vector3d(0, 0, 1));
        await Assert.That(draft.AngleRadians).IsEqualTo(-.125);
    }

    /// <summary>Refuses a missing normal, unusably short pull, or nonfinite draft input.</summary>
    [Test]
    public async Task Should_refuse_invalid_draft_input()
    {
        var normal = new Vector3d(0, 0, 1);
        await Assert.That(() => new SurfaceDraft(new(default, default), normal, .125)).Throws<ArgumentException>();
        await Assert.That(() => new SurfaceDraft(new(default, normal), new(1e-13, 0, 0), .125)).Throws<ArgumentException>();
        await Assert.That(() => new SurfaceDraft(new(default, new(double.NaN, 0, 1)), normal, .125)).Throws<ArgumentException>();
        await Assert.That(() => new SurfaceDraft(new(default, normal), normal, double.PositiveInfinity)).Throws<ArgumentOutOfRangeException>();
    }
}
