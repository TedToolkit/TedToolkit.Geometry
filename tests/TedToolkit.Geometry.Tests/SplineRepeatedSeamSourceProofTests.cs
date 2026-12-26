namespace TedToolkit.Geometry.Tests;

internal sealed class SplineRepeatedSeamSourceProofTests
{
    [Test]
    [Arguments(false, 1d)]
    [Arguments(true, 1d)]
    [Arguments(false, -1d)]
    [Arguments(true, -1d)]
    public async Task Should_assign_a_double_root_at_a_shared_knot_only_to_the_lower_edge_of_the_next_cell(
        bool swap, double sign)
    {
        // The two plane fields are sign*(1-u)^2 and sign*u^2 in local coordinates.
        var surface = new BSplineSurface(2, 1,
            [new(0, 0, sign), new(0, 1, sign), new(.25, 0, 0), new(.25, 1, 0),
                new(.5, 0, 0), new(.5, 1, 0), new(.75, 0, 0), new(.75, 1, 0),
                new(1, 0, sign), new(1, 1, sign)],
            [0, 0, 0, .5, .5, 1, 1, 1], [0, 0, 1, 1]);
        if (swap)
            surface = surface.SwapUV();
        var patch = SurfaceIntersections.PrepareSplineIntersectionPatch(surface);
        var plane = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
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
