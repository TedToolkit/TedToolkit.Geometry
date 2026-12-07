namespace TedToolkit.Geometry.Tests;

internal sealed class GetNormalAngleRoundoffTests
{
    /// <summary>Verifies the zero-angle floor, the transition, and the inverse-angle roundoff allowance.</summary>
    [Test]
    public async Task Should_match_the_native_angle_roundoff()
    {
        var expected = (await CurvatureSampleReference.Read())["seam-angle-roundoff"];
        var floor = expected[0];
        double[] angles = [0, floor, 2 * floor, 6.8e-4, .1, 1.5];
        for (var i = 0; i < angles.Length; i++)
            await Assert.That(SeamContinuityQueries.GetNormalAngleRoundoff(angles[i])).IsEqualTo(expected[i]).Within(1e-20);
    }
}
