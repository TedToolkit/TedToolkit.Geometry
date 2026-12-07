using TedToolkit.Geometry.Tests.BSplineSurfaceTests;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed class CurveFaceIntersectionTests
{
}

internal static class CurveBrepIntersectionFixtures
{
    internal static Brep CreateHoledBox()
    {
        Point3d[] square = [default, new(10, 0, 0), new(10, 10, 0), new(0, 10, 0)];
        var edges = Enumerable.Range(0, square.Length)
            .Select(i => SweepBrepReference.Line(square[i], square[(i + 1) % square.Length])).ToList();
        edges.Add(new Circle3d(Frame3d.Identity.Translate(new(5, 5, 0)), 2).ToBSplineCurve());
        return BrepPrimitives.CreateLinearSweep(edges.ToArray(), new(0, 0, 1), 10);
    }
}
