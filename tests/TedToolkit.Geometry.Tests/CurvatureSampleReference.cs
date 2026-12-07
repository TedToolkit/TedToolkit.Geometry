namespace TedToolkit.Geometry.Tests;

internal static class CurvatureSampleReference
{
    private static readonly double[] LinearKnots = [0, 0, 1, 1];
    private static readonly double[] QuadraticKnots = [0, 0, 0, 1, 1, 1];
    private static readonly double[] CreaseKnots = [0, 0, 0, .5, .5, 1, 1, 1];
    private static readonly double[] ArcWeights = [1, Math.Sqrt(.5), 1];

    internal static ICurve3d Curve(string name) => name switch
    {
        "arc" => new BSplineCurve(2, [new(3, 0, 0), new(3, 3, 0), new(0, 3, 0)], QuadraticKnots, ArcWeights),
        "cusp" => new BSplineCurve(3, [new(-1, 0, 0), new(1, 0, 0), new(-1, 0, 0), new(1, 0, 0)],
            [0, 0, 0, 0, 1, 1, 1, 1]),
        "crease" => new BSplineCurve(2, [new(0, 0, 0), new(1, 1, 0), new(2, 0, 0), new(3, 0, 0), new(4, 0, 0)],
            CreaseKnots),
        _ => throw new ArgumentOutOfRangeException(nameof(name)),
    };

    internal static (Brep Body, Point3d Start) Edge(bool closed)
    {
        var curve = new BSplineCurve(3, [default, new(3, 4, 0), new(4, -1, 1), default], [2, 2, 2, 2, 8, 8, 8, 8]);
        var interval = closed ? new ParameterInterval(2, 8) : new(3, 6);
        var start = curve.Evaluate(interval.Min);
        var vertices = closed ? new BrepVertex[] { new(start) } : [new(start), new(curve.Evaluate(interval.Max))];
        var body = new Brep(vertices, [new(curve, interval, new(0), new(closed ? 0 : 1))], [], [], [], []);
        return (body, start);
    }

    internal static BSplineSurface Surface(string name) => name switch
    {
        "cylinder" => new(2, 1, [new(3, 0, 0), new(3, 0, 4), new(3, 3, 0), new(3, 3, 4), new(0, 3, 0), new(0, 3, 4)],
            QuadraticKnots, LinearKnots, [1, 1, ArcWeights[1], ArcWeights[1], 1, 1]),
        "pole" => new(1, 1, [default, new(0, 1, 0), default, new(2, 1, 1)], LinearKnots, LinearKnots),
        "crease" => new(2, 1, [default, new(0, 0, 1), new(1, 1, 0), new(1, 1, 1), new(2, 0, 0), new(2, 0, 1),
            new(3, 0, 0), new(3, 0, 1), new(4, 0, 0), new(4, 0, 1)], CreaseKnots, LinearKnots),
        _ => throw new ArgumentOutOfRangeException(nameof(name)),
    };

    internal static Brep Face(BSplineSurface surface, bool reversed = false) =>
        new([], [], [], [new(surface, [], reversed)], [], []);

    internal static Task<IReadOnlyDictionary<string, double[]>> Read() =>
        SolidCoreReference.ReadObservations("geometric_queries", "TEDTOOLKIT_GEOMETRIC_QUERIES_REFERENCE");

    internal static async Task Check(string name, CurvatureSample3d[] actual, double tolerance = 1e-12)
    {
        var expected = (await Read())[name];
        await Assert.That(actual.Length).IsEqualTo((int)expected[0]);
        for (var i = 0; i < actual.Length; i++)
        {
            var sample = actual[i];
            var offset = 1 + 6 * i;
            var point = new Point3d(expected[offset], expected[offset + 1], expected[offset + 2]);
            var vector = new Vector3d(expected[offset + 3], expected[offset + 4], expected[offset + 5]);
            await Assert.That(sample.Point.OffsetFrom(point).Length).IsLessThan(tolerance).Because($"station {i} position");
            await Assert.That(sample.Curvature.Subtract(vector).Length).IsLessThan(tolerance).Because($"station {i} curvature");
        }
    }
}
