namespace TedToolkit.Geometry.Tests;

internal static class BSplineVolumeFixture
{
    internal static BSplineVolume Create(bool flatU = false)
    {
        var controls = new Point3d[32];
        var weights = new double[controls.Length];
        var index = 0;
        for (var i = 0; i < 4; i++)
        for (var j = 0; j < 2; j++)
        for (var k = 0; k < 4; k++)
        {
            var u = flatU ? 0 : i;
            controls[index] = new(-2 * u + j, u + j, k + .25 * j);
            weights[index++] = 1 + i + j + k;
        }
        return new(2, 1, 1, controls, [-1, -1, -1, 0, 2, 2, 2], [8, 8, 10, 10], [.5, .5, 2, 2, 4, 4], weights);
    }
}
