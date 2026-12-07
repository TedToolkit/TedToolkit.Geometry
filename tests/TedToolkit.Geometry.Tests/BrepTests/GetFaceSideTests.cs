namespace TedToolkit.Geometry.Tests;

internal sealed class GetFaceSideTests
{
    /// <summary>Checks signed separation, exact tolerance, projection off the trimmed rectangle, and reversal.</summary>
    [Test]
    [Arguments("front", 1, 1, 3, 1e-9, false)]
    [Arguments("back", 1, 1, -3, 1e-9, false)]
    [Arguments("tolerance", 1, 1, .125, .125, false)]
    [Arguments("exterior", 12, -2, .5, 1e-9, false)]
    [Arguments("exterior-in-plane", 12, -2, 0d, 0d, false)]
    [Arguments("turned-front", 1, 1, 3, 1e-9, true)]
    [Arguments("turned-back", 1, 1, -3, 1e-9, true)]
    [Arguments("turned-on", 1, 1, 0d, 0d, true)]
    public async Task Should_match_the_native_sheet_side(string name, double x, double y, double z, double tolerance, bool reversed)
    {
        var side = FacePointGeometryReference.Plane(reversed).GetFaceSide(new(0), new(x, y, z), tolerance);
        await FacePointGeometryReference.CheckSide(name, side);
    }

    /// <summary>Checks side classification using a curved surface normal and the limiting normal at a sphere pole.</summary>
    [Test]
    [Arguments("saddle")]
    [Arguments("pole")]
    public async Task Should_match_curved_native_supports(string name)
    {
        var isPole = name == "pole";
        var body = isPole ? BrepPrimitives.CreateSphere(Frame3d.Identity, 4) : FacePointGeometryReference.Saddle();
        var point = isPole ? new Point3d(0, 0, 6) : new(.2, -.35, .1);
        await FacePointGeometryReference.CheckSide(name, body.GetFaceSide(new(0), point, 1e-7));
    }

    /// <summary>Checks that bad points and invalid side tolerances are refused before projection.</summary>
    [Test]
    public async Task Should_reject_invalid_side_inputs()
    {
        var body = FacePointGeometryReference.Plane();
        var native = (await CurvatureSampleReference.Read())["point-face-invalid"];
        await Assert.That(native.Take(3).All(status => status == 1)).IsTrue();
        Action badPoint = () => body.GetFaceSide(new(0), new(double.NaN, 0, 0), 1e-9);
        Action negative = () => body.GetFaceSide(new(0), default, -1);
        Action infinite = () => body.GetFaceSide(new(0), default, double.PositiveInfinity);
        await Assert.That(badPoint).Throws<ArgumentException>();
        await Assert.That(negative).Throws<ArgumentOutOfRangeException>();
        await Assert.That(infinite).Throws<ArgumentOutOfRangeException>();
    }
}
