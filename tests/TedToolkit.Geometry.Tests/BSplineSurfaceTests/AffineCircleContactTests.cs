// SPDX-License-Identifier: Apache-2.0
// Replays the circle/plane contact in SolidCore's intersect.api_intersectors fixtures and golden results.

namespace TedToolkit.Geometry.Tests.BSplineSurfaceTests;

internal sealed class AffineCircleContactTests
{
    private static readonly Circle3d Circle = new(Frame3d.Identity.Translate(new(5, 5, 0)), 3);

    /// <summary>Replays both geometric roots and the two source parameters of the shared circle seam.</summary>
    [Test]
    public async Task Should_keep_both_seam_parameters_when_a_circle_meets_a_tilted_patch()
    {
        var patch = TiltedPatch();
        var result = patch.IntersectCurve(Circle, 1e-8);
        var hits = result.Points.ToArray();

        await Assert.That(result.Overlaps.Length).IsEqualTo(0);
        await Assert.That(hits.Length).IsEqualTo(3);
        await AssertHit(hits[0], 0, .8, 8, SplineKnotSide.Right);
        await AssertHit(hits[1], Math.PI, .2, 2, SplineKnotSide.Right);
        await AssertHit(hits[2], Math.Tau, .8, 8, SplineKnotSide.Left);
    }

    /// <summary>Keeps the authored seam when an accepted circle frame is only nearly orthogonal.</summary>
    [Test]
    public async Task Should_keep_the_exact_seam_on_an_almost_orthogonal_circle_chart()
    {
        var skew = Math.ScaleB(1, -41);
        await Assert.That(Frame3d.TryCreate(new(5, 5, 0), new(1, 0, 0), new(skew, 1, 0), out var frame)).IsTrue();
        var hits = TiltedPatch().IntersectCurve(new Circle3d(frame, 3), 1e-8).Points.ToArray();

        await Assert.That(hits.Length).IsEqualTo(3);
        await Assert.That(hits[0].CurveParameter).IsEqualTo(0);
        await Assert.That(hits[2].CurveParameter).IsEqualTo(Math.Tau);
        await AssertHit(hits[0], 0, .8, 8, SplineKnotSide.Right);
        await AssertHit(hits[1], Math.PI, .2, 2, SplineKnotSide.Right);
        await AssertHit(hits[2], Math.Tau, .8, 8, SplineKnotSide.Left);
    }

    /// <summary>Retains only the source stations and points admitted by the requested curve and surface windows.</summary>
    [Test]
    public async Task Should_clip_the_circle_parameters_and_surface_rectangle()
    {
        var patch = TiltedPatch();
        var sourceCut = patch.IntersectCurve(Circle, 1e-8, new(Math.PI / 4, 5 * Math.PI / 4)).Points.ToArray();
        var upperSeam = patch.IntersectCurve(Circle, 1e-8, new(1.5 * Math.PI, Math.Tau)).Points.ToArray();
        var uvCut = patch.IntersectCurve(Circle, 1e-8, surfaceDomain: new(0, 0, .5, 1)).Points.ToArray();

        await Assert.That(sourceCut.Length).IsEqualTo(1);
        await Assert.That(upperSeam.Length).IsEqualTo(1);
        await Assert.That(uvCut.Length).IsEqualTo(1);
        await AssertHit(sourceCut[0], Math.PI, .2, 2, SplineKnotSide.Right);
        await AssertHit(upperSeam[0], Math.Tau, .8, 8, SplineKnotSide.Left);
        await AssertHit(uvCut[0], Math.PI, .2, 2, SplineKnotSide.Right);
    }

    /// <summary>Retains the interior contacts of a long affine patch with a small skew in its stored axes.</summary>
    [Test]
    public async Task Should_invert_the_authored_surface_edges_before_clipping_circle_contacts()
    {
        var lengthU = Math.ScaleB(1, 40);
        var lengthV = Math.ScaleB(1, 29);
        var skew = -Math.ScaleB(1, -12);
        var patch = new BSplineSurface(1, 1,
            [default, new(skew, lengthV, 0), new(lengthU, 0, 0), new(lengthU + skew, lengthV, 0)],
            [0, 0, 1, 1], [0, 0, 1, 1]);
        await Assert.That(Frame3d.TryCreate(new(lengthU / 2, .125, 0), new(1, 0, 0), new(0, 0, 1), out var frame)).IsTrue();
        var circle = new Circle3d(frame, 3);
        var hits = patch.IntersectCurve(circle, 1e-8).Points.ToArray();

        var expectedV = .125 / lengthV;
        await Assert.That(hits.Length).IsEqualTo(3);
        await Assert.That(hits[0].CurveParameter).IsEqualTo(0);
        await Assert.That(hits[1].CurveParameter).IsEqualTo(Math.PI).Within(1e-12);
        await Assert.That(hits[2].CurveParameter).IsEqualTo(Math.Tau);
        await Assert.That(hits[0].SurfaceParameters.X).IsEqualTo(.5 + 3 / lengthU).Within(1e-15);
        await Assert.That(hits[1].SurfaceParameters.X).IsEqualTo(.5 - 3 / lengthU).Within(1e-15);
        await Assert.That(hits[2].SurfaceParameters.X).IsEqualTo(hits[0].SurfaceParameters.X);
        foreach (var hit in hits)
        {
            await Assert.That(hit.SurfaceParameters.Y).IsEqualTo(expectedV).Within(1e-16);
            await Assert.That(hit.Distance).IsLessThanOrEqualTo(1e-8);
        }

        var cut = patch.IntersectCurve(circle, 1e-8, surfaceDomain: new(0, 0, 1, expectedV / 2));
        await Assert.That(cut.Points.Length).IsEqualTo(0);
    }

    /// <summary>Keeps an exact tangency singular, nearby transverse points distinct, and an offset miss empty.</summary>
    [Test]
    public async Task Should_distinguish_a_tangent_circle_from_two_nearby_roots_and_a_miss()
    {
        var tangent = VerticalPatch(8).IntersectCurve(Circle, 1e-8).Points.ToArray();
        var nearby = VerticalPatch(8 - 1e-10).IntersectCurve(Circle, 1e-8).Points.ToArray();
        var miss = VerticalPatch(8 + 1e-10).IntersectCurve(Circle, 1e-8);

        await Assert.That(tangent.Length).IsEqualTo(1);
        await Assert.That(tangent[0].CurveParameter).IsEqualTo(Math.PI / 2).Within(1e-12);
        await Assert.That(nearby.Length).IsEqualTo(2);
        await Assert.That(nearby[0].CurveParameter).IsLessThan(Math.PI / 2);
        await Assert.That(nearby[1].CurveParameter).IsGreaterThan(Math.PI / 2);
        await Assert.That(miss.Points.Length).IsEqualTo(0);
        await Assert.That(miss.Overlaps.Length).IsEqualTo(0);
    }

    /// <summary>Keeps a representable root near the seam at its own angle.</summary>
    [Test]
    public async Task Should_not_snap_a_distinct_root_to_the_circle_seam()
    {
        var y = 5 + Math.ScaleB(1, -45);
        var hits = VerticalPatch(y).IntersectCurve(Circle, 1e-8).Points.ToArray();

        await Assert.That(hits.Length).IsEqualTo(2);
        await Assert.That(hits[0].CurveParameter).IsGreaterThan(0);
        await Assert.That(hits[0].CurveParameter).IsLessThan(1e-14);
        await Assert.That(hits[1].CurveParameter).IsLessThan(Math.PI);
    }

    /// <summary>Retains the intrinsic root angles after translation or refuses when evaluated lifts cannot be matched.</summary>
    [Test]
    public async Task Should_not_turn_two_translated_roots_into_a_false_seam()
    {
        var y = Math.ScaleB(1, 52);
        var circle = new Circle3d(Frame3d.Identity.Translate(new(5, y, 0)), 3);
        var patch = new BSplineSurface(1, 1, [new(0, y, -1), new(0, y + 1, 3), new(10, y, -1), new(10, y + 1, 3)],
            [0, 0, 1, 1], [0, 0, 1, 1]);

        CurveSurfacePointIntersection[] hits;
        try
        {
            hits = patch.IntersectCurve(circle, 1e-8).Points.ToArray();
        }
        catch (ArithmeticException)
        {
            return;
        }

        var expected = Math.Asin(1d / 12);
        await Assert.That(hits.Length).IsEqualTo(2);
        await Assert.That(hits[0].CurveParameter).IsEqualTo(expected).Within(1e-12);
        await Assert.That(hits[1].CurveParameter).IsEqualTo(Math.PI - expected).Within(1e-12);
        await Assert.That(hits[0].SurfaceParameters.Y).IsEqualTo(.25).Within(1e-12);
        await Assert.That(hits[1].SurfaceParameters.Y).IsEqualTo(.25).Within(1e-12);
        await Assert.That(Math.Max(hits[0].Distance, hits[1].Distance)).IsLessThanOrEqualTo(1e-8);
    }

    /// <summary>Requires the intrinsic angle to stay accurate when the patch's coordinate scale is much larger.</summary>
    [Test]
    public async Task Should_not_mask_the_intrinsic_angle_error_with_a_large_patch_resolution()
    {
        var n = Math.ScaleB(1, 42);
        const double d = 3.751953125;
        var circle = new Circle3d(Frame3d.Identity, 5);
        var patch = new BSplineSurface(1, 1,
            [new(4 * n, -3 * n + d, -1), new(-4 * n, 3 * n + d, -1),
                new(4 * n, -3 * n + d, 1), new(-4 * n, 3 * n + d, 1)], [0, 0, 1, 1], [0, 0, 1, 1]);

        CurveSurfacePointIntersection[] hits;
        try
        {
            hits = patch.IntersectCurve(circle, 1e-8).Points.ToArray();
        }
        catch (ArithmeticException)
        {
            return;
        }

        var phase = Math.Atan2(4, 3);
        var opening = Math.Acos(4 * d / 25);
        await Assert.That(hits.Length).IsEqualTo(2);
        await Assert.That(hits[0].CurveParameter).IsEqualTo(phase - opening).Within(1e-9);
        await Assert.That(hits[1].CurveParameter).IsEqualTo(phase + opening).Within(1e-9);
        await Assert.That(Math.Max(hits[0].Distance, hits[1].Distance)).IsLessThanOrEqualTo(1e-8);
    }

    /// <summary>Refuses an oblique tangency when interval arithmetic cannot separate it from two roots.</summary>
    [Test]
    public async Task Should_not_split_an_oblique_tangency_after_normalizing_the_plane()
    {
        var circle = new Circle3d(Frame3d.Identity, 1);
        var patch = new BSplineSurface(1, 1, [new(3, -1, -1), new(-1, 2, -1), new(3, -1, 1), new(-1, 2, 1)],
            [0, 0, 1, 1], [0, 0, 1, 1]);

        await Assert.That(() => patch.IntersectCurve(circle, 1e-8)).Throws<ArithmeticException>();
    }

    /// <summary>Leaves coplanar overlap and a nearly affine twisted patch outside the isolated circle path.</summary>
    [Test]
    public async Task Should_refuse_a_coplanar_circle_or_a_nonaffine_patch()
    {
        var coplanar = new BSplineSurface(1, 1, [new(0, 0, 0), new(0, 10, 0), new(10, 0, 0), new(10, 10, 0)],
            [0, 0, 1, 1], [0, 0, 1, 1]);
        var twisted = new BSplineSurface(1, 1, [new(0, 0, -5), new(0, 10, 5), new(10, 0, -5), new(10, 10, 5 + 1e-13)],
            [0, 0, 1, 1], [0, 0, 1, 1]);

        await Assert.That(() => coplanar.IntersectCurve(Circle, 1e-8)).Throws<NotSupportedException>();
        await Assert.That(() => twisted.IntersectCurve(Circle, 1e-8)).Throws<NotSupportedException>();
    }

    private static async Task AssertHit(CurveSurfacePointIntersection hit, double angle, double u, double x,
        SplineKnotSide side)
    {
        await Assert.That(hit.CurveParameter).IsEqualTo(angle).Within(1e-12);
        await Assert.That(hit.CurveSide).IsEqualTo(side);
        await Assert.That(hit.SurfaceParameters.X).IsEqualTo(u).Within(1e-12);
        await Assert.That(hit.SurfaceParameters.Y).IsEqualTo(.5).Within(1e-12);
        await Assert.That(hit.CurvePoint.X).IsEqualTo(x).Within(1e-12);
        await Assert.That(hit.CurvePoint.Y).IsEqualTo(5).Within(1e-12);
        await Assert.That(hit.CurvePoint.Z).IsEqualTo(0).Within(1e-12);
        await Assert.That(hit.Distance).IsLessThanOrEqualTo(1e-12);
    }

    private static BSplineSurface TiltedPatch() =>
        new(1, 1, [new(0, 0, -5), new(0, 10, 5), new(10, 0, -5), new(10, 10, 5)], [0, 0, 1, 1], [0, 0, 1, 1]);

    private static BSplineSurface VerticalPatch(double y) =>
        new(1, 1, [new(0, y, -5), new(0, y, 5), new(10, y, -5), new(10, y, 5)], [0, 0, 1, 1], [0, 0, 1, 1]);
}
