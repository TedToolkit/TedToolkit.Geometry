using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class SurfaceMorphBodyTests
{
    private static readonly PlanarSurface3d Base = new(default, new(1, 0, 0), new(0, 1, 0));
    private static readonly BSplineSurface Target = new(2, 1,
        [new(0, 0, 0), new(0, 1, 0), new(.5, 0, 0), new(.5, 1, 0), new(1, 0, 1), new(1, 1, 1)],
        [0, 0, 0, 1, 1, 1], [0, 0, 1, 1]);

    [Test]
    public async Task Should_refit_a_closed_portable_body_with_shared_edges_and_unchanged_uv_trims()
    {
        const double scale = .15;
        const double tolerance = .002;
        var source = BrepPrimitives.CreateBox(default, .24, .30, .37).Translate(new(.22, .26, .1));
        var domain = new Bounds2d(0, 0, 1, 1);
        var map = new SurfaceMorphMap(Base, domain, Target, domain,
            new(OffsetMode: SurfaceMorphOffsetMode.Translate, Scale: scale));
        await Assert.That(source.TryMorphAffine(map, out _)).IsFalse();
        await Assert.That(BrepOperations.TryMorph(BrepConverter.ToRecord(source), map, tolerance, out var record)).IsTrue();
        var body = BrepConverter.ToKernel(record!);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.CheckTopology().Length).IsEqualTo(0);
        await Assert.That(body.Edges.Length).IsEqualTo(source.Edges.Length);
        await Assert.That(body.Loops.Length).IsEqualTo(source.Loops.Length);
        await Assert.That(body.Vertices.Length).IsEqualTo(source.Vertices.Length);
        for (var i = 0; i < body.Vertices.Length; i++)
        {
            var point = source.Vertices[i].Point;
            var expected = new Point3d(point.X, point.Y, point.Z + scale * point.X * point.X);
            await Assert.That(body.Vertices[i].Point.OffsetFrom(expected).Length).IsLessThanOrEqualTo(1e-12);
        }

        for (var i = 0; i < body.Faces.Length; i++)
        {
            var before = source.Faces[i];
            var after = body.Faces[i];
            await Assert.That(after.Loops.ToArray()).IsEquivalentTo(before.Loops.ToArray());
            await Assert.That(after.Surface.ActiveSurfaceBounds).IsEqualTo(before.Surface.ActiveSurfaceBounds);
            var uv = before.Surface.ActiveSurfaceBounds.Midpoint;
            var point = before.Surface.Evaluate(uv.X, uv.Y);
            var expected = new Point3d(point.X, point.Y, point.Z + scale * point.X * point.X);
            await Assert.That(after.Surface.Evaluate(uv.X, uv.Y).OffsetFrom(expected).Length).IsLessThanOrEqualTo(tolerance / 4);
        }

        await Assert.That(body.GetVolume()).IsEqualTo(.24 * .30 * .37).Within(.00015);
    }

    [Test]
    public async Task Should_refuse_a_nonlinear_body_morph_when_the_source_projection_can_clamp()
    {
        var source = BrepPrimitives.CreateBox(default, .24, .30, .37).Translate(new(.22, .26, .1));
        var map = new SurfaceMorphMap(Base, new(.4, 0, 1, 1), Target, new(0, 0, 1, 1),
            new(OffsetMode: SurfaceMorphOffsetMode.Translate));
        await Assert.That(source.TryMorph(map, .002, out var body)).IsFalse();
        await Assert.That(body).IsNull();
        await Assert.That(source.IsManifoldSolid).IsTrue();
    }
}
