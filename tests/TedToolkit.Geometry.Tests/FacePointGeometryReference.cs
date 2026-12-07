using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal static class FacePointGeometryReference
{
    internal static Bounds2d TrimDomain { get; } = new(.2, .3, .6, .7);

    internal static Brep Plane(bool reversed = false)
    {
        var plane = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        return new([], [], [], [new(plane, new(0, 0, 10, 10), [], reversed)], [], []);
    }

    internal static Brep Saddle(bool reversed = false) =>
        new([], [], [], [new(SaddleSurface(), [], reversed)], [], []);

    internal static BrepRecord TrimmedSaddleRecord()
    {
        var surface = SaddleSurface();
        var modeled = TrimDomain;
        var trimmed = BrepPrimitives.CreateRectangularSplineSheet(surface.Extract(modeled), null);
        var record = BrepConverter.ToRecord(trimmed);
        var face = record.Faces[0] with
        {
            Surface = SurfaceConverter.WriteSpline(surface),
            ModeledDomain = new(modeled.Min.X, modeled.Min.Y, modeled.Max.X, modeled.Max.Y),
        };
        return record with { Faces = [face] };
    }

    internal static async Task CheckSide(string name, BrepFaceSide? side)
    {
        var expected = (await CurvatureSampleReference.Read())[$"point-side-{name}"].Single() switch
        {
            1 => BrepFaceSide.Front,
            -1 => BrepFaceSide.Back,
            0 => BrepFaceSide.On,
            _ => (BrepFaceSide?)null,
        };
        await Assert.That(side).IsEqualTo(expected);
    }

    internal static async Task CheckCurvatures(BrepFacePrincipalCurvatures actual, double[] native)
    {
        const double tolerance = 8e-7;
        await Assert.That(actual.MaximumPrincipalCurvature).IsEqualTo(native[0]).Within(tolerance);
        await Assert.That(actual.MinimumPrincipalCurvature).IsEqualTo(native[1]).Within(tolerance);
        await Assert.That(actual.GaussianCurvature).IsEqualTo(native[2]).Within(tolerance);
        await Assert.That(actual.MeanCurvature).IsEqualTo(native[3]).Within(tolerance);
        await Assert.That(actual.MaximumPrincipalDirection.Length).IsEqualTo(1d).Within(2e-12);
        await Assert.That(actual.MinimumPrincipalDirection.Length).IsEqualTo(1d).Within(2e-12);
        await Assert.That(Math.Abs(actual.MaximumPrincipalDirection.Dot(actual.MinimumPrincipalDirection))).IsLessThan(2e-12);
        await Assert.That(Math.Abs(actual.MaximumPrincipalDirection.Dot(actual.Normal))).IsLessThan(2e-12);
        await Assert.That(Math.Abs(actual.MinimumPrincipalDirection.Dot(actual.Normal))).IsLessThan(2e-12);
        if (Math.Abs(native[0] - native[1]) > tolerance)
        {
            var first = new Vector3d(native[4], native[5], native[6]);
            var second = new Vector3d(native[7], native[8], native[9]);
            await Assert.That(Math.Abs(actual.MaximumPrincipalDirection.Dot(first))).IsEqualTo(1d).Within(2e-10);
            await Assert.That(Math.Abs(actual.MinimumPrincipalDirection.Dot(second))).IsEqualTo(1d).Within(2e-10);
        }
    }

    private static BSplineSurface SaddleSurface() =>
        new(1, 1, [new(-1, -1, 1), new(-1, 1, -1), new(1, -1, -1), new(1, 1, 1)], [0, 0, 1, 1], [0, 0, 1, 1]);
}
