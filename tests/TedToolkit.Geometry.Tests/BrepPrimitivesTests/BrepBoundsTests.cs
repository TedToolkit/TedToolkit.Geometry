namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed class BrepBoundsTests
{
    private static Brep CreateBox() => BrepPrimitives.CreateBox(Frame3d.Identity, 10, 7, 4);

    private static Brep CreateSphere() => BrepPrimitives.CreateSphere(Frame3d.Identity.Translate(new(1, -3, 4)), 2);
}
