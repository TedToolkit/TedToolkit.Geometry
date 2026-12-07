namespace TedToolkit.Geometry.Tests.BSplineCurveTests;

internal sealed class TryGetAnalyticGeometryTests
{
    private static readonly Point3d Center = new(1, -2, 3);

    /// <summary>Matches native recovery of uniform lines and directed circular traces from splines.</summary>
    [Test]
    [Arguments("line")]
    [Arguments("line-clipped")]
    [Arguments("line-weighted")]
    [Arguments("line-constant")]
    [Arguments("cubic-spline")]
    [Arguments("rational-arc")]
    [Arguments("clipped-arc")]
    [Arguments("major-arc")]
    [Arguments("full-circle")]
    [Arguments("ellipse-spline")]
    public async Task Should_match_the_native_type_and_the_selected_geometry(string name)
    {
        var row = (await AnalyticCurveReference.Read())[name];
        var spline = CreateSpline(name);
        ParameterInterval? range = name switch
        {
            "line-clipped" => new(3, 5),
            "clipped-arc" => new(.2, .75),
            _ => null,
        };
        var found = spline.TryGetAnalyticGeometry(out var geometry, range);

        await Assert.That(found).IsEqualTo(row[0] > 0);
        var cache = spline.CreateSubdivision(new(.01, Math.PI / 12), range);
        await Assert.That(cache.AnalyticGeometry).IsEqualTo(geometry);
        if (row[0] == 1)
        {
            var line = (LineSegment3d)geometry!;
            await AnalyticCurveReference.CheckPoint(line.Start, row, 1);
            await AnalyticCurveReference.CheckPoint(line.End, row, 4);
        }
        else if (row[0] == 2)
        {
            var arc = (CircularArc3d)geometry!;
            await Assert.That(arc.Circle.Radius).IsEqualTo(row[1]).Within(1e-10);
            await AnalyticCurveReference.CheckPoint(arc.Circle.Center, row, 3);
            await AnalyticCurveReference.CheckPoint(arc.Circle.Frame.ZAxis.AsPoint(), row, 6);
            await AnalyticCurveReference.CheckPoint(arc.Circle.Evaluate(arc.StartAngleRadians), row, 9);
            await AnalyticCurveReference.CheckPoint(arc.Circle.Evaluate(arc.EndAngleRadians), row, 12);
            if (range is null)
                await Assert.That(arc.EndAngleRadians - arc.StartAngleRadians).IsEqualTo(row[2]).Within(1e-10);
            else
                await Assert.That(arc.EndAngleRadians - arc.StartAngleRadians).IsLessThan(row[2]);
        }
    }

    private static BSplineCurve CreateSpline(string name) => name switch
    {
        "line-weighted" => new(1, [new(1, 2, 1), new(5, 4, 1)], [2, 2, 6, 6], [1, 2]),
        "line-constant" => new(1, [new(1, 2, 1), new(1, 2, 1)], [2, 2, 6, 6]),
        "line" or "line-clipped" => new(1, [new(1, 2, 1), new(5, 4, 1)], [2, 2, 6, 6]),
        "cubic-spline" => new(3, [default, new(1, 2, 0), new(3, -1, 1), new(4, 1, 0)], [0, 0, 0, 0, 1, 1, 1, 1]),
        "full-circle" => new Circle3d(Frame(), 3).ToBSplineCurve(),
        "major-arc" => new CircularArc3d(new Circle3d(Frame(reversed: true), 3), 0, 3 * Math.PI / 2).ToBSplineCurve(),
        "ellipse-spline" => new EllipticalArc3d(new Ellipse3d(Frame(), 4, 2), 0, Math.PI / 2).ToBSplineCurve(),
        _ => new CircularArc3d(new Circle3d(Frame(), 3), 0, Math.PI / 2).ToBSplineCurve(),
    };

    private static Frame3d Frame(bool reversed = false) =>
        Frame3d.TryCreate(Center, new(1, 0, 0), new(0, reversed ? -1 : 1, 0), out var frame) ? frame :
            throw new InvalidOperationException("The test frame must be valid.");
}

internal static class AnalyticCurveReference
{
    internal static Task<IReadOnlyDictionary<string, double[]>> Read() =>
        SolidCoreReference.ReadObservations("analytic_curve_geometry", "TEDTOOLKIT_ANALYTIC_CURVE_GEOMETRY_REFERENCE");

    internal static async Task CheckPoint(Point3d point, double[] row, int start, double tolerance = 1e-10) =>
        await Assert.That(point.OffsetFrom(new(row[start], row[start + 1], row[start + 2])).Length).IsLessThan(tolerance);
}
