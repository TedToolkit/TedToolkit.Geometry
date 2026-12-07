using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class CreateClosedControlPointSplineTests
{
    private static readonly Coordinate3[] Polygon = [default, new(4, 0, 0), new(5, 2, 1), new(2, 4, -1), new(-1, 2, 0)];

    /// <summary>Checks wrapped knots and controls against SolidCore and the required continuity across the seam.</summary>
    [Test]
    [Arguments("linear", 1)]
    [Arguments("cubic", 3)]
    public async Task Should_keep_periodic_control_order_and_seam_continuity(string name, int degree)
    {
        var curve = CurveOperations.CreateClosedControlPointSpline(Polygon, degree);
        await EditPointFitReference.CheckRecord(curve, (await EditPointFitReference.Read())[$"closed-{name}"]);
        var spline = (BSplineCurve)CurveConverter.ToKernel(curve);
        var incoming = new Vector3d[degree - 1];
        var outgoing = new Vector3d[degree - 1];
        var start = spline.EvaluateDerivatives(0, outgoing);
        var end = spline.EvaluateDerivatives(1, incoming);
        await Assert.That(start.OffsetFrom(end).Length).IsLessThan(1e-12);
        for (var i = 0; i < incoming.Length; i++)
            await Assert.That(incoming[i].Subtract(outgoing[i]).Length).IsLessThan(1e-10);
    }

    /// <summary>Checks rejection of too few controls and a degree that cannot wrap around the polygon.</summary>
    [Test]
    public async Task Should_refuse_short_polygons_and_invalid_degrees()
    {
        var invalid = (await EditPointFitReference.Read())["editpoints-invalid"];
        await Assert.That(invalid[^2]).IsEqualTo(1);
        await Assert.That(invalid[^1]).IsEqualTo(1);
        Action shortPolygon = () => CurveOperations.CreateClosedControlPointSpline(Polygon[..2], 1);
        Action degree = () => CurveOperations.CreateClosedControlPointSpline(Polygon, 5);
        await Assert.That(shortPolygon).Throws<ArgumentOutOfRangeException>();
        await Assert.That(degree).Throws<ArgumentOutOfRangeException>();
    }
}
