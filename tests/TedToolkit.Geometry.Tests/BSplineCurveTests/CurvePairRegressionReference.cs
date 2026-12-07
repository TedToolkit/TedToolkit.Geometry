namespace TedToolkit.Geometry.Tests.BSplineCurveTests;

internal sealed record CurvePairRegressionReference(BSplineCurve First, BSplineCurve Second, double Tolerance,
    CurvePairRegressionReference.PointPair[] Pairs)
{
    public readonly record struct PointPair(double U, double V, Point3d First, Point3d Second, double Gap);

    public static CurvePairRegressionReference Read(ReadOnlyMemory<double> values)
    {
        var index = 0;
        double Next() => values.Span[index++];
        Point3d ReadPoint() => new(Next(), Next(), Next());
        var tolerance = Next();
        var first = ReadSpline();
        var second = ReadSpline();
        var pairs = new PointPair[(int)Next()];
        for (var i = 0; i < pairs.Length; i++)
            pairs[i] = new(Next(), Next(), ReadPoint(), ReadPoint(), Next());
        if (index != values.Length)
            throw new InvalidDataException("The native curve-pair record has unread fields.");
        return new(first, second, tolerance, pairs);

        BSplineCurve ReadSpline()
        {
            var degree = (int)Next();
            var length = (int)Next();
            var knots = new double[degree + length + 1];
            var controls = new Point3d[length];
            var weights = new double[length];
            for (var i = 0; i < knots.Length; i++)
                knots[i] = Next();
            for (var i = 0; i < length; i++)
            {
                controls[i] = ReadPoint();
                weights[i] = Next();
            }
            return BSplineCurve.FromControlNet(degree, controls, knots, weights.All(weight => weight == 1) ? [] : weights);
        }
    }
}
