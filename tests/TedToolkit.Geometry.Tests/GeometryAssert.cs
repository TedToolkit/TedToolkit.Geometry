namespace TedToolkit.Geometry.Tests;

internal static class GeometryAssert
{
    public static async Task Close(double actual, double expected, string location)
    {
        var error = Math.Abs(actual - expected);
        var tolerance = 1e-12 + 1e-11 * Math.Abs(expected);
        await Assert.That(error).IsLessThanOrEqualTo(tolerance).Because(location);
    }
}
