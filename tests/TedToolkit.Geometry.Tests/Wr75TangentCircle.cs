namespace TedToolkit.Geometry.Tests;

internal static class Wr75TangentCircle
{
    internal static BSplineSurface Quartic(double sign = 1, double offset = 0, bool rational = false)
    {
        double[] square = [4, 0, -4d / 3, 0, 4];
        double[] fourth = [16, -16, 16, -16, 16];
        double[] knots = [0, 0, 0, 0, 0, 1, 1, 1, 1, 1];
        var controls = new Point3d[25];
        var weights = rational ? new double[25] : [];
        for (var i = 0; i < 5; i++)
        for (var j = 0; j < 5; j++)
        {
            var x = i - 2d;
            var y = j - 2d;
            var height = fourth[i] + fourth[j] + 2 * square[i] * square[j] - 2 * (square[i] + square[j]) + 1;
            var z = sign * height + offset;
            var index = 5 * i + j;
            if (rational)
            {
                // Retain affine x and y after division by the positive 1 + x/8 weight field.
                var weight = 1 + x / 8;
                weights[index] = weight;
                controls[index] = new((x + square[i] / 8) / weight, y, z / weight);
            }
            else
                controls[index] = new(x, y, z);
        }
        return new(4, 4, controls, knots, knots, weights);
    }

    internal static BSplineSurface PlanarSpline() => new(1, 1,
        [new(-3, -3, 0), new(-3, 3, 0), new(3, -3, 0), new(3, 3, 0)], [0, 0, 1, 1], [0, 0, 1, 1]);
}
