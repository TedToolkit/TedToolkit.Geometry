using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class CreateControlPointSplineTests
{
    /// <summary>Checks uniform knots and the degree reduction required by short control polygons.</summary>
    [Test]
    [Arguments("uniform", 5, 3, 3)]
    [Arguments("reduced", 3, 3, 2)]
    [Arguments("line", 2, 17, 1)]
    public async Task Should_match_native_control_polygon_creation(string name, int count, int degree, int actualDegree)
    {
        var points = ControlPolygonReference.Profile[..count];
        var record = CurveOperations.CreateControlPointSpline(points, degree);
        await EditPointFitReference.CheckRecord(record, (await EditPointFitReference.Read())[$"cv-{name}"]);
        await Assert.That(record.Degree).IsEqualTo(actualDegree);
        var curve = CurveConverter.ToKernel(record);
        await Assert.That(curve.Evaluate(0)).IsEqualTo(new Point3d(points[0].X, points[0].Y, points[0].Z));
        await Assert.That(curve.Evaluate(1)).IsEqualTo(new Point3d(points[^1].X, points[^1].Y, points[^1].Z));
    }
}
