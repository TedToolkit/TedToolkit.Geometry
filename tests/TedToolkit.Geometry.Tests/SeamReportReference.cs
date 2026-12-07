namespace TedToolkit.Geometry.Tests;

internal static class SeamReportReference
{
    internal static LineSegment3d Line => new(default, new(0, 1, 0));

    internal static async Task CheckAngle(string name, double? angle)
    {
        var expected = (await CurvatureSampleReference.Read())[$"seam-max-angle-{name}"];
        if (expected[0] == 0)
            await Assert.That(angle).IsNull();
        else
        {
            await Assert.That(angle).IsNotNull();
            await Assert.That(angle!.Value).IsEqualTo(expected[1]).Within(5e-8);
        }
    }

    internal static BrepEdgeId PeriodicSelfSeam(Brep body)
    {
        return Enumerable.Range(0, body.Edges.Length).Select(index => new BrepEdgeId(index)).Single(edge =>
        {
            var uses = body.GetRadialEdgeUses(edge);
            return uses.Length == 2 && uses[0].Face == uses[1].Face;
        });
    }

    internal static Brep StitchedGraph()
    {
        var plane = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        var flat = BrepPrimitives.CreatePlanarRectangle(plane, new(-1, 0, 0, 1));
        ReadOnlySpan<double> heights = [0, 0, 1d / 12, 7d / 24, .75];
        var points = new Point3d[10];
        for (var i = 0; i < heights.Length; i++)
        {
            points[2 * i] = new(i / 4d, 0, heights[i]);
            points[2 * i + 1] = new(i / 4d, 1, 2 * heights[i]);
        }
        var graph = BrepPrimitives.CreateRectangularSplineSheet(new(4, 1, points, [0, 0, 0, 0, 0, 1, 1, 1, 1, 1], [0, 0, 1, 1]), null);
        return BrepStitcher.StitchAndOrient([flat, graph], 1e-6);
    }
}
