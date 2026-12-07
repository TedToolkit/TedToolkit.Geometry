namespace TedToolkit.Geometry.Tests;

internal static class MixedCornerReference
{
    internal static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("mixed_corner", "TEDTOOLKIT_MIXED_CORNER_REFERENCE");

    internal static Point3d NativeRailSeed() =>
        new Point3d(36, 0, 10).Midpoint(new(40 - 8 * Math.Sin(.5), 8 * (1 - Math.Cos(.5)), 10));

    internal static BSplineSurface ReadRound(double[] row)
    {
        var degreeU = (int)row[0];
        var degreeV = (int)row[1];
        var countU = (int)row[2];
        var countV = (int)row[3];
        var uKnots = row.AsSpan(4, countU + degreeU + 1);
        var vKnots = row.AsSpan(4 + uKnots.Length, countV + degreeV + 1);
        var offset = 4 + uKnots.Length + vKnots.Length;
        var points = new Point3d[countU * countV];
        var weights = new double[points.Length];
        for (var i = 0; i < points.Length; i++)
        {
            var w = weights[i] = row[offset + 3];
            points[i] = new(row[offset] / w, row[offset + 1] / w, row[offset + 2] / w);
            offset += 4;
        }
        return new(degreeU, degreeV, points, uKnots, vKnots, weights);
    }

    internal static HomogeneousBSplineCurve ReadCurve(double[] row)
    {
        var degree = (int)row[0];
        var breakCount = (int)row[1];
        var knots = new List<double>();
        for (var i = 0; i < breakCount; i++)
        {
            var multiplicity = i == 0 || i == breakCount - 1 ? degree + 1 : degree;
            for (var j = 0; j < multiplicity; j++)
                knots.Add(row[2 + i]);
        }
        var points = new List<HomogeneousPoint3d>();
        for (var i = 0; i < breakCount - 1; i++)
        for (var j = i == 0 ? 0 : 1; j <= degree; j++)
        {
            var offset = 2 + breakCount + 4 * (i * (degree + 1) + j);
            points.Add(new(new(row[offset], row[offset + 1], row[offset + 2]), row[offset + 3]));
        }
        return new(degree, points.ToArray(), knots.ToArray());
    }
}
