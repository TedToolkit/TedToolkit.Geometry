using System.Runtime.CompilerServices;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed class CreateCurveSweepTests
{
    [UnsafeAccessor(UnsafeAccessorKind.Constructor)]
    private static extern BrepFace NewFace(BSplineSurface surface, BrepLoopId[] loops);

    [UnsafeAccessor(UnsafeAccessorKind.Constructor)]
    private static extern Brep NewBrep(BrepVertex[] vertices, BrepEdge[] edges, BrepLoop[] loops, BrepFace[] faces,
        BrepShell[] shells, BrepRegion[] regions);
}
