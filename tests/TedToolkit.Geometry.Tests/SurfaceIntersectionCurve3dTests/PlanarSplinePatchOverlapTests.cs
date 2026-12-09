namespace TedToolkit.Geometry.Tests;

internal sealed class PlanarSplinePatchOverlapTests
{
    private static readonly Bounds2d Unit = new(0, 0, 1, 1);

    /// <summary>Replays the partial operation on the plane and its own spline in pin101_coincidence.</summary>
    [Test]
    public async Task Should_prove_the_native_shared_edges_with_the_same_inward_direction()
    {
        var plane = new PlanarSurface3d(new(1, 2, 3), new(2, 0, 0), new(0, 3, 0));
        var spline = Patch([new(1, 2, 3), new(1, 5, 3), new(3, 2, 3), new(3, 5, 3)]);

        await Assert.That(SurfaceIntersections.TryProvePlaneSplinePatchOverlap(plane, Unit, spline, 1e-6, out var partial))
            .IsTrue();
        await Assert.That(partial).IsEqualTo(new PlanePatchCoincidence(true, -1));
        await Assert.That(SurfaceIntersections.TryCheckWholePlanePatchCoincidence(plane, Unit, spline, 1e-6, out var whole))
            .IsTrue();
        await Assert.That(whole).IsEqualTo(new PlanePatchCoincidence(true, 0));
    }

    /// <summary>Uses proper boundary crossings even though every peer corner lies outside the plane rectangle.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_prove_the_strict_boundary_crossings_of_a_convex_non_affine_peer(bool weighted)
    {
        var plane = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        var spline = Patch([new(-.5, .25, 0), new(-.5, .75, 0), new(1.5, .25, 0), new(1.5, .875, 0)],
            weighted ? [1, 2, 3, 4] : []);

        await Assert.That(SurfaceIntersections.TryProvePlaneSplinePatchOverlap(plane, Unit, spline, 1e-6, out var partial))
            .IsTrue();
        await Assert.That(partial).IsEqualTo(new PlanePatchCoincidence(true, -1));
    }

    /// <summary>Leaves outside contacts and uncertified support geometry undecided.</summary>
    [Test]
    public async Task Should_decline_opposed_shared_edges_corner_contact_and_nonexact_support()
    {
        var plane = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        BSplineSurface[] unsupported =
        [
            Patch([new(1, 0, 0), new(1, 1, 0), new(2, 0, 0), new(2, 1, 0)]),
            Patch([new(1, 1, 0), new(1, 2, 0), new(2, 1, 0), new(2, 2, 0)]),
            Patch([new(0, 0, 1e-7), new(0, 1, 1e-7), new(1, 0, 1e-7), new(1, 1, 1e-7)]),
            Patch([new(0, 0, 0), new(0, 1, 0), new(1, 0, 0), new(1, 1, 1e-7)]),
        ];
        foreach (var spline in unsupported)
        {
            await Assert.That(SurfaceIntersections.TryProvePlaneSplinePatchOverlap(plane, Unit, spline, 1e-6, out var result))
                .IsFalse();
            await Assert.That(result).IsEqualTo(new PlanePatchCoincidence(false, -1));
        }
    }

    /// <summary>Checks the chart half-plane even when a skew reference tangent has positive inward-axis alignment.</summary>
    [Test]
    public async Task Should_decline_a_shared_edge_on_the_opposite_side_of_a_skew_plane_chart()
    {
        var plane = new PlanarSurface3d(default, new(1, 0, 0), new(1, 1, 0));
        var spline = Patch([new(0, 0, 0), new(3, -1, 0), new(1, 0, 0), new(4, -1, 0)]);

        await Assert.That(SurfaceIntersections.TryProvePlaneSplinePatchOverlap(plane, Unit, spline, 1e-6, out var result))
            .IsFalse();
        await Assert.That(result).IsEqualTo(new PlanePatchCoincidence(false, -1));
    }

    /// <summary>Uses the first native point drop when the entire opposite patch lies inside the reference rectangle.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_prove_strict_spline_containment_with_an_exact_midpoint(bool weighted)
    {
        var plane = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        // The four weighted controls have an exact midpoint (.625, .625).
        var spline = Patch([new(.25, .25, 0), new(.25, .75, 0), new(.75, .25, 0), new(.875, .75, 0)],
            weighted ? [1, 2, 1, 4] : []);

        await Assert.That(SurfaceIntersections.TryProvePlaneSplinePatchOverlap(plane, Unit, spline, 1e-6, out var overlap))
            .IsTrue();
        await Assert.That(overlap).IsEqualTo(new PlanePatchCoincidence(true, 0));
    }

    [Test]
    public async Task Should_prove_the_reverse_containment_when_the_first_drop_also_succeeds()
    {
        var plane = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        var spline = Patch([new(-.5, -.5, 0), new(-.5, 1.5, 0), new(1.5, -.5, 0), new(1.5, 1.5, 0)]);

        await Assert.That(SurfaceIntersections.TryProvePlaneSplinePatchOverlap(plane, Unit, spline, 1e-6, out var overlap))
            .IsTrue();
        await Assert.That(overlap).IsEqualTo(new PlanePatchCoincidence(true, 0));
    }

    [Test]
    public async Task Should_retain_the_clamped_first_drop_distance_when_only_the_reverse_midpoint_proves_overlap()
    {
        var plane = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        var gap = Math.ScaleB(1, -18);
        var spline = Patch([new(-1 + gap, -1.5, 0), new(-1 + gap, 2.5, 0),
            new(3 + gap, -1.5, 0), new(3 + gap, 2.5, 0)]);

        // The native plane fast drop clamps (1 + gap, .5) to (1, .5).
        await Assert.That(spline.Evaluate(.5, .5)).IsEqualTo(new Point3d(1 + gap, .5, 0));
        await Assert.That(spline.Evaluate((1.5 - gap) / 4, .5)).IsEqualTo(plane.Evaluate(.5, .5));
        await Assert.That(SurfaceIntersections.TryProvePlaneSplinePatchOverlap(plane, Unit, spline, 1e-6, out var overlap))
            .IsTrue();
        await Assert.That(overlap).IsEqualTo(new PlanePatchCoincidence(true, gap));
    }

    [Test]
    public async Task Should_decline_an_unresolved_midpoint_inverse_or_first_drop()
    {
        var plane = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        var nonrepresentable = Patch([new(.25, .25, 0), new(.25, .75, 0), new(.75, .25, 0), new(.875, .75, 0)],
            [1, 1, 1, 2]);
        var reverseOnly = Patch([new(-1, -1, 0), new(-1, 3, 0), new(5, -1, 0), new(5, 3, 0)]);
        var gap = Math.ScaleB(1, -18);
        // The reference midpoint is at natural V = 5/12 in this peer.
        var unrepresentableInverse = Patch([new(-1 + gap, -.75, 0), new(-1 + gap, 2.25, 0),
            new(3 + gap, -.75, 0), new(3 + gap, 2.25, 0)]);

        foreach (var spline in new[] { nonrepresentable, reverseOnly, unrepresentableInverse })
        {
            await Assert.That(SurfaceIntersections.TryProvePlaneSplinePatchOverlap(plane, Unit, spline, 1e-6, out var overlap))
                .IsFalse();
            await Assert.That(overlap).IsEqualTo(new PlanePatchCoincidence(false, -1));
        }
    }

    private static BSplineSurface Patch(Point3d[] controls, ReadOnlySpan<double> weights = default) =>
        new(1, 1, controls, [0, 0, 1, 1], [0, 0, 1, 1], weights);
}
