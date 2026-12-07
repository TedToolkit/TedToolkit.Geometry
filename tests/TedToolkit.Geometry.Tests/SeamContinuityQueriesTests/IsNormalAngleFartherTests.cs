namespace TedToolkit.Geometry.Tests;

internal sealed class IsNormalAngleFartherTests
{
    /// <summary>Verifies comparisons at zero and nonzero angles, including NaN and differences within the allowances.</summary>
    [Test]
    public async Task Should_match_the_native_rounded_comparison()
    {
        var expected = (await CurvatureSampleReference.Read())["seam-angle-comparison"];
        (double Angle, double Reference)[] angles = [(double.NaN, .1), (.1, .1), (5e-8, 0), (1e-7, 0), (.1 + 1e-15, .1), (.1 + 1e-12, .1)];
        for (var i = 0; i < angles.Length; i++)
            await Assert.That(SeamContinuityQueries.IsNormalAngleFarther(angles[i].Angle, angles[i].Reference)).IsEqualTo(expected[i] == 1);
    }
}
