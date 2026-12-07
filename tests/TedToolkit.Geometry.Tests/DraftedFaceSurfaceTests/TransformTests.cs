using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.DraftedFaceSurfaceTests;

internal sealed class TransformTests
{
    /// <summary>Moves both stored forms and the neutral plane as SolidCore does under a uniform scale and rigid turn.</summary>
    [Test]
    [Arguments("oblique")]
    [Arguments("pin")]
    [Arguments("cone")]
    public async Task Should_match_the_native_rebuilt_draft_after_a_similarity(string name)
    {
        var (source, samples) = await SolidCoreReference.ReadRecord("draft_surface", "TEDTOOLKIT_DRAFT_SURFACE_REFERENCE", name + "-definition");
        var (moved, _) = await SolidCoreReference.ReadRecord("draft_surface", "TEDTOOLKIT_DRAFT_SURFACE_REFERENCE", name + "-moved-definition");
        var original = (DraftedFaceSurface)SurfaceConverter.ToKernel(SurfaceConverter.FromSolidCoreDraftRecord(source));
        var expected = (DraftedFaceSurface)SurfaceConverter.ToKernel(SurfaceConverter.FromSolidCoreDraftRecord(moved));
        var turn = Transform3d.CreateAxisRotation(new(1, 2, 3), new(0, .6, .8), .7);
        var transform = Transform3d.CreateUniformScale(default, 2).Then(turn);
        var result = original.Transform(transform);
        await Assert.That(turn.TryGetFrame(out var placement)).IsTrue();
        var reopened = (DraftedFaceSurface)SurfaceConverter.ToKernel(
            SurfaceOperations.Transform(SurfaceConverter.ToRecord(original), placement, new(2, 2, 2)));
        await Assert.That(reopened.Form.ActiveSurfaceBounds).IsEqualTo(original.Form.ActiveSurfaceBounds);
        await Assert.That(reopened.Draft.AngleRadians).IsEqualTo(expected.Draft.AngleRadians);
        await Assert.That(reopened.Draft.NeutralPlane.Origin.OffsetFrom(expected.Draft.NeutralPlane.Origin).Length).IsLessThan(1e-10);
        await Assert.That(reopened.Draft.NeutralPlane.Normal.Subtract(expected.Draft.NeutralPlane.Normal).Length).IsLessThan(1e-12);
        await Assert.That(reopened.Draft.PullDirection.Subtract(expected.Draft.PullDirection).Length).IsLessThan(1e-12);
        var row = samples[name];
        for (var i = 12; i < row.Length; i += 8)
        {
            var (u, v) = (row[i], row[i + 1]);
            await Assert.That(reopened.Evaluate(u, v).OffsetFrom(expected.Evaluate(u, v)).Length).IsLessThan(1e-9);
            await Assert.That(reopened.OriginalForm.Evaluate(u, v).OffsetFrom(expected.OriginalForm.Evaluate(u, v)).Length).IsLessThan(1e-9);
            await Assert.That(result.Evaluate(u, v).OffsetFrom(reopened.Evaluate(u, v)).Length).IsLessThan(1e-12);
        }
    }

    /// <summary>Requires an orientation-preserving uniform scale to keep the draft definition.</summary>
    [Test]
    public async Task Should_refuse_nonuniform_and_reflected_maps()
    {
        var (source, _) = await SolidCoreReference.ReadRecord("draft_surface", "TEDTOOLKIT_DRAFT_SURFACE_REFERENCE", "pin-definition");
        var original = (DraftedFaceSurface)SurfaceConverter.ToKernel(SurfaceConverter.FromSolidCoreDraftRecord(source));
        await Assert.That(() => original.Transform(Transform3d.Identity.Scale(new(1, 2, 1)))).Throws<ArgumentException>();
        await Assert.That(() => original.Transform(Transform3d.CreatePlaneReflection(default, new(1, 0, 0)))).Throws<ArgumentException>();
    }
}
