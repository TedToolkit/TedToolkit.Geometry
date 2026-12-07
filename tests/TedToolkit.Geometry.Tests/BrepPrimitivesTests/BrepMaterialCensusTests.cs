namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed class BrepMaterialCensusTests
{

    private static Brep CreateBox(double x, double y, double z, double side) =>
        BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(x, y, z)), side, side, side);
}
