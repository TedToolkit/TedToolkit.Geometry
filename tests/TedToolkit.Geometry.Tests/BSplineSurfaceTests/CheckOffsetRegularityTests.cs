namespace TedToolkit.Geometry.Tests.BSplineSurfaceTests;

internal sealed class CheckOffsetRegularityTests
{
    /// <summary>Replays the cylinder offset before, at and beyond the radius using the rational net itself.</summary>
    [Test]
    public async Task Should_distinguish_exact_collapse_from_a_strict_fold()
    {
        await Match(Cylinder(), "cylinder", [-9, -10, -10.5, 2]);
    }

    /// <summary>Replays the strict fold and regular offsets on one and two spans of the same extruded parabola.</summary>
    [Test]
    public async Task Should_check_every_span_of_a_parabolic_extrusion()
    {
        var one = TryFindOffsetSingularityTests.Extrusion([new(-10, 0), new(0, 10), new(10, 0)], [0, 0, 0, 1, 1, 1]);
        var two = TryFindOffsetSingularityTests.Extrusion([new(-10, 0), new(-5, 5), new(5, 5), new(10, 0)],
            [0, 0, 0, .5, 1, 1, 1]);
        await Match(one, "parabola", [2, 5, 9.5, -11, 11]);
        await Match(two, "two-spline-spans", [9.5, 11]);
        await Match(one, "clipped-parabola", [11, 15], new(0, .1, .3, .9));
    }

    /// <summary>Replays the decision on a flat patch whose parameter tangent vanishes at a corner.</summary>
    [Test]
    public async Task Should_leave_a_basis_with_a_singular_normal_unproven()
    {
        var surface = new BSplineSurface(2, 1,
            [new(0, 0, 0), new(0, 10, 0), new(5, 0, 0), new(0, 15, 0), new(10, 0, 0), new(5, 15, 0)],
            [0, 0, 0, 1, 1, 1], [0, 0, 1, 1]);
        await Match(surface, "flat-pole", [1, -1]);
    }

    /// <summary>Replays the high-degree rational normal construction without introducing an unnecessary weight factor.</summary>
    [Test]
    public async Task Should_certify_a_degree_elevated_rational_cylinder()
    {
        var elevated = Cylinder().ElevateDegreeU(7).ElevateDegreeV(3);
        await Match(elevated, "septic-cylinder", [2, -9, -10.5]);
    }

    /// <summary>Checks the positive determinant of a flat rectangle and cancellation before constructing patches.</summary>
    [Test]
    public async Task Should_check_the_plane_at_zero_offset_and_honor_cancellation()
    {
        var plane = TryFindOffsetSingularityTests.Extrusion([new(0, 0), new(1, 0), new(2, 0)], [0, 0, 0, 1, 1, 1]);
        await Assert.That(plane.CheckOffsetRegularity(0).Status).IsEqualTo(SurfaceOffsetRegularity.Regular);
        await Assert.That(plane.CheckOffsetRegularity(0, new(0, 0, 1, 0)).Status)
            .IsEqualTo(SurfaceOffsetRegularity.Regular);
        await Assert.That(() => plane.CheckOffsetRegularity(1, cancellationToken: new(true))).Throws<OperationCanceledException>();
    }

    [Test]
    public async Task Should_certify_original_knot_cells_past_the_refinement_allowance()
    {
        // SolidCore's 20,000-patch budget is additional to the original surface cells.
        // A planar bilinear net tests that distinction without a full aircraft wall fit.
        const int spans = 142;
        const int count = spans + 1;
        var knots = new double[count + 2];
        for (var i = 0; i < count; i++)
            knots[i + 1] = i;
        knots[^1] = spans;
        var controls = new Point3d[count * count];
        for (var u = 0; u < count; u++)
            for (var v = 0; v < count; v++)
                controls[u * count + v] = new(u, v, 0);
        var plane = new BSplineSurface(1, 1, controls, knots, knots);
        var decision = plane.CheckOffsetRegularity(1);
        await Assert.That(decision.Status).IsEqualTo(SurfaceOffsetRegularity.Regular);
        await Assert.That(decision.FoldParameters).IsNull();
        await Assert.That(decision.EstimatedOffsetLimit).IsNull();
    }

    [Test]
    [Arguments(false, true)]
    [Arguments(true, false)]
    [Arguments(true, true)]
    public async Task Should_prove_regular_parabolic_offsets_on_unsteppable_parameter_boxes(bool narrowU, bool narrowV)
    {
        var h = Math.BitIncrement(1d);
        double[] u = narrowU ? [1, 1, 1, h, h, h] : [0, 0, 0, 1, 1, 1];
        double[] v = narrowV ? [1, 1, h, h] : [0, 0, 1, 1];
        var surface = NarrowParabola(u, v, 2);

        // The parabola's apex radius is 10. Its determinant forms need refinement
        // even when the available physical parameter grid has no interior point.
        var regular = surface.CheckOffsetRegularityCounted(9.5, out var examined);
        await Assert.That(regular.Status).IsEqualTo(SurfaceOffsetRegularity.Regular);
        await Assert.That(examined).IsGreaterThan(1L);
        await Assert.That(examined).IsLessThanOrEqualTo(129L);

        if (!narrowU)
        {
            await Assert.That(surface.CheckOffsetRegularity(5).Status).IsEqualTo(SurfaceOffsetRegularity.Regular);
            await Assert.That(surface.CheckOffsetRegularity(11).Status).IsEqualTo(SurfaceOffsetRegularity.Fold);
        }
    }

    [Test]
    public async Task Should_give_each_narrow_knot_span_its_own_refinement_cap()
    {
        const int spans = 40;
        var v = new double[spans + 3];
        v[0] = v[1] = 1;
        for (var i = 2; i <= spans + 1; i++)
            v[i] = Math.BitIncrement(v[i - 1]);
        v[^1] = v[^2];
        var surface = NarrowParabola([0, 0, 0, 1, 1, 1], v, spans + 1);
        var regular = surface.CheckOffsetRegularityCounted(9.5, out var examined);
        await Assert.That(regular.Status).IsEqualTo(SurfaceOffsetRegularity.Regular);
        await Assert.That(examined).IsGreaterThan(spans);
        await Assert.That(examined).IsLessThanOrEqualTo(spans * 129L);
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_bound_the_narrow_search_of_a_vanishing_normal_corner(bool bothAxesNarrow)
    {
        // The quadratic Bernstein controls for the native complex-square patch
        // (u²-v², 2uv, 0) have a zero normal at the minimum-parameter corner.
        double[] square = [0, 0, 1];
        double[] linear = [0, .5, 1];
        var points = new Point3d[9];
        for (var i = 0; i < 3; i++)
        for (var j = 0; j < 3; j++)
            points[3 * i + j] = new(square[i] - square[j], 2 * linear[i] * linear[j], 0);
        var h = Math.BitIncrement(1d);
        double[] u = [1, 1, 1, h, h, h];
        double[] v = bothAxesNarrow ? u : [0, 0, 0, 1, 1, 1];
        var surface = new BSplineSurface(2, 2, points, u, v);
        var unresolved = surface.CheckOffsetRegularityCounted(.5, out var examined);
        await Assert.That(unresolved.Status).IsEqualTo(SurfaceOffsetRegularity.Unproven);
        await Assert.That(unresolved.FoldParameters).IsNull();
        await Assert.That(examined).IsGreaterThan(1L);
        await Assert.That(examined).IsLessThanOrEqualTo(129L);
    }

    private static BSplineSurface NarrowParabola(double[] u, double[] v, int countV)
    {
        Point2d[] parabola = [new(-10, 0), new(0, 10), new(10, 0)];
        var controls = new Point3d[parabola.Length * countV];
        for (var i = 0; i < parabola.Length; i++)
        for (var j = 0; j < countV; j++)
            controls[i * countV + j] = new(parabola[i].X, parabola[i].Y, 20 * j);
        return new(2, 1, controls, u, v);
    }

    private static async Task Match(BSplineSurface surface, string key, double[] distances, Bounds2d? domain = null)
    {
        var reference = await SolidCoreReference.ReadObservations("offset_regularity", "TEDTOOLKIT_OFFSET_REGULARITY_REFERENCE");
        var row = reference[key];
        await Assert.That(row.Length).IsEqualTo(2 * distances.Length);
        for (var i = 0; i < distances.Length; i++)
        {
            var distance = distances[i];
            var actual = surface.CheckOffsetRegularity(distance, domain);
            await Assert.That((int)actual.Status).IsEqualTo((int)row[2 * i]).Because($"{key} at {distance}");
            if (actual.Status != SurfaceOffsetRegularity.Fold)
            {
                await Assert.That(actual.FoldParameters).IsNull();
                await Assert.That(actual.EstimatedOffsetLimit).IsNull();
                continue;
            }
            await Assert.That(actual.EstimatedOffsetLimit!.Value).IsEqualTo(row[2 * i + 1]).Within(1e-9);
            var witness = actual.FoldParameters!.Value;
            var box = domain ?? surface.ActiveSurfaceBounds;
            await Assert.That(box.U.Contains(witness.X) && box.V.Contains(witness.Y)).IsTrue();
            await Assert.That(surface.TryEvaluateCurvature(witness.X, witness.Y, out var curvature)).IsTrue();
            var determinant = (1 - distance * curvature.MinimumPrincipalCurvature) *
                (1 - distance * curvature.MaximumPrincipalCurvature);
            await Assert.That(determinant).IsLessThan(0d);
        }
    }

    private static BSplineSurface Cylinder()
    {
        var weight = Math.Sqrt(.5);
        return TryFindOffsetSingularityTests.Extrusion([new(10, 0), new(10, 10), new(0, 10)], [0, 0, 0, 1, 1, 1],
            [1, 1, weight, weight, 1, 1]);
    }
}
