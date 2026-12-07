using System.Runtime.CompilerServices;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed class FaceBoundsWithoutEdgesTests
{
    [Test]
    [Arguments("flat", 0.0, 0.0)]
    [Arguments("bulged", 4.0, 0.0)]
    [Arguments("positive-control-limit", 1e300, 0.0)]
    [Arguments("negative-control-limit", -1e300, 0.0)]
    [Arguments("vertex-limit", 0.0, -1e151)]
    public async Task Should_match_pinned_tight_face_bounds_and_refusals(string name, double height, double vertexZ)
    {
        var observations = await SolidCoreReference.ReadObservations("face_bounds_without_edges",
            "TEDTOOLKIT_FACE_BOUNDS_WITHOUT_EDGES_REFERENCE");
        var native = observations[name];
        var degree = height == 0 ? 1 : 2;
        var knots = degree == 1 ? new double[] { 0, 0, 1, 1 } : [0, 0, 0, 1, 1, 1];
        var controls = (from u in Enumerable.Range(0, degree + 1)
                        from v in Enumerable.Range(0, degree + 1)
                        select new Point3d((double)u / degree, (double)v / degree, u == 1 && v == 1 ? height : 0)).ToArray();
        var surface = new BSplineSurface(degree, degree, controls, knots, knots);
        var point = new Point3d(0, 0, vertexZ);
        var body = BrepTestTopology.NewBody([new(point)], [], [NewPointLoop([], new(0))],
            [BrepTestTopology.NewFace(surface, [new(0)])],
            [BrepTestTopology.NewShell(new(0), [new(new(0), false), new(new(0), true)], [])],
            [BrepTestTopology.NewRegion(true, [new(0)], true)]);

        if (native[0] == 0)
        {
            await Assert.That(() => body.GetFaceBounds(new(0), BrepBoundsMode.Tight)).Throws<ArithmeticException>();
            return;
        }

        var bounds = body.GetFaceBounds(new(0), BrepBoundsMode.Tight);
        var nativeMin = new Point3d(native[1], native[2], native[3]);
        var nativeMax = new Point3d(native[4], native[5], native[6]);
        await Assert.That(bounds.Min.OffsetFrom(nativeMin).Length).IsLessThan(1e-9);
        await Assert.That(bounds.Max.OffsetFrom(nativeMax).Length).IsLessThan(1e-9);
        await Assert.That(body.GetBounds(BrepBoundsMode.Tight)).IsEqualTo(bounds);
        var loose = body.GetFaceBounds(new(0));
        await Assert.That(loose.Contains(bounds.Min) && loose.Contains(bounds.Max)).IsTrue();
        for (var u = 0; u <= 4; u++)
        for (var v = 0; v <= 4; v++)
            await Assert.That(bounds.Contains(surface.Evaluate(u / 4d, v / 4d))).IsTrue();
    }

    [UnsafeAccessor(UnsafeAccessorKind.Constructor)]
    private static extern BrepLoop NewPointLoop(BrepTrim[] trims, BrepVertexId? vertex);
}
