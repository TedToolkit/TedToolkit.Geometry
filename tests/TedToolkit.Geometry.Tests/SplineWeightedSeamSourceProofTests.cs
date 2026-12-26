namespace TedToolkit.Geometry.Tests;

internal sealed class SplineWeightedSeamSourceProofTests
{
    [Test]
    [Arguments(false, 1d)]
    [Arguments(true, 1d)]
    [Arguments(false, -1d)]
    [Arguments(true, -1d)]
    public async Task Should_own_the_weighted_double_root_on_both_sides_of_the_frame_origin(
        bool swap, double sign)
    {
        // At z = sign the two homogeneous fields have local coefficients
        // (−sign, 0, 0) and (0, 0, −sign), including the nonunit middle poles.
        var w = Math.Sqrt(.5);
        var surface = new BSplineSurface(2, 1,
            [new(0, 0, 0), new(0, 1, 0), new(.25, 0, sign), new(.25, 1, sign),
                new(.5, 0, sign), new(.5, 1, sign), new(.75, 0, sign), new(.75, 1, sign),
                new(1, 0, 0), new(1, 1, 0)],
            [0, 0, 0, .5, .5, 1, 1, 1], [0, 0, 1, 1],
            [1, 1, w, w, 1, 1, w, w, 1, 1]);
        if (swap)
            surface = surface.SwapUV();
        var patch = SurfaceIntersections.PrepareSplineIntersectionPatch(surface);
        var plane = new PlanarSurface3d(new(0, 0, sign), new(1, 0, 0), new(0, 1, 0));
        await Assert.That(patch.Pieces.Length).IsEqualTo(2);
        var earlier = patch.Pieces.Span[0];
        var later = patch.Pieces.Span[1];
        await Assert.That(earlier.TryTraceImplicitCell(plane, 1e-6, out var empty)).IsTrue();
        await Assert.That(empty!.Sections.IsEmpty && empty.IsolatedContacts.IsEmpty && empty.Junctions.IsEmpty).IsTrue();
        await Assert.That(later.TryTraceImplicitCell(plane, 1e-6, out var trace)).IsTrue();
        await Assert.That(trace!.Sections.Length).IsEqualTo(1);
        var section = trace.Sections.Span[0];
        await Assert.That(section.IsTangent).IsTrue();
        var middle = section.Evaluate(section.SweepInterval.Midpoint);
        await Assert.That(swap ? middle.Y : middle.X).IsEqualTo(.5).Within(1e-12);
    }
}
