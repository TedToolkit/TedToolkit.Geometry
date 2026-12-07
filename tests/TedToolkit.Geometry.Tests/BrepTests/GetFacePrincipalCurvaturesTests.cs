using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests;

internal sealed class GetFacePrincipalCurvaturesTests
{
    /// <summary>Checks the projected point, oriented frame, and convex-positive principal pair on native fixtures.</summary>
    [Test]
    [Arguments("plane", 12d, -2d, 3d)]
    [Arguments("sphere", 3d, 4d, 5d)]
    [Arguments("pole", 0d, 0d, 6d)]
    [Arguments("cylinder", 5d, 2d, 6d)]
    [Arguments("saddle-center", 0d, 0d, .5)]
    [Arguments("saddle", .2, -.35, .1)]
    [Arguments("saddle-turned", .2, -.35, .1)]
    [Arguments("saddle-outside-trim", .8, .1, .1)]
    public async Task Should_match_the_native_projected_geometry(string name, double x, double y, double z)
    {
        var body = name switch
        {
            "plane" => FacePointGeometryReference.Plane(),
            "sphere" or "pole" => BrepPrimitives.CreateSphere(Frame3d.Identity, 4),
            "cylinder" => BrepPrimitives.CreateCylinder(Frame3d.Identity, 3, 10),
            "saddle-turned" => FacePointGeometryReference.Saddle(reversed: true),
            "saddle-outside-trim" => BrepConverter.ToKernel(FacePointGeometryReference.TrimmedSaddleRecord()),
            _ => FacePointGeometryReference.Saddle(),
        };
        var expected = (await CurvatureSampleReference.Read())[$"point-principal-{name}"];
        var result = body.GetFacePrincipalCurvatures(new(0), new(x, y, z));
        if (expected[0] == 0)
        {
            await Assert.That(result).IsNull();
            return;
        }

        await Assert.That(result).IsNotNull();
        var actual = result!.Value;
        await Assert.That(actual.Point.OffsetFrom(new(expected[1], expected[2], expected[3])).Length).IsLessThan(5e-7);
        await Assert.That(actual.Normal.Subtract(new(expected[4], expected[5], expected[6])).Length).IsLessThan(5e-7);
        await FacePointGeometryReference.CheckCurvatures(actual, expected[7..]);

        if (name == "saddle-outside-trim")
            await Assert.That(actual.SurfaceParameters.X).IsGreaterThan(FacePointGeometryReference.TrimDomain.Max.X);
    }

    /// <summary>Checks refusal of nonfinite query coordinates.</summary>
    [Test]
    public async Task Should_reject_an_invalid_spatial_query()
    {
        var body = FacePointGeometryReference.Plane();
        await Assert.That((await CurvatureSampleReference.Read())["point-face-invalid"][3]).IsEqualTo(1d);
        Action query = () => body.GetFacePrincipalCurvatures(new(0), new(double.NaN, 0, 0));
        await Assert.That(query).Throws<ArgumentException>();
    }
}
