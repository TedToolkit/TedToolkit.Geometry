namespace TedToolkit.Geometry.Tests;

internal sealed class StitchObliqueRayParityTests
{
    // solidcore-kernel/src/topology/brep/p3.rs::orient_ray_votes and ray_inside.
    // The lower plane's +Z ray has direction unit(unit(r) + Z). At height one it has
    // shifted by r.xy / (|r| + r.z). Each corresponding sample on the upper sheet
    // returns along the opposite ray. Translation changes every vote on a narrow pair.
    [Test]
    [Arguments(.05, .04, false, true)]
    [Arguments(.05, .04, true, false)]
    [Arguments(6d, .0004, false, true)]
    [Arguments(6d, .0004, true, false)]
    [Arguments(6d, 4d, false, false)]
    public async Task Should_classify_open_sheet_pairs_by_the_pinned_oblique_ray(double width, double height,
        bool shiftUpper, bool uncertain)
    {
        const double x = 1.23456, y = 2.34567, z = 3.45678;
        var denominator = Math.Sqrt(x * x + y * y + z * z) + z;
        var shift = shiftUpper ? new Vector3d(x / denominator, y / denominator, 1) : new Vector3d(0, 0, 1);
        var lower = BrepPrimitives.CreatePlanarRectangle(default, width, height);
        var upper = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity.Translate(shift), width, height);
        Brep[] pair = [lower, upper];

        var outward = BrepStitcher.OrientTrimmedSurfaces(pair);
        var inward = BrepStitcher.OrientTrimmedSurfaces(pair, normalsOutward: false);
        await Assert.That(outward.MaybeNotClosedSolid).IsEqualTo(uncertain);
        await Assert.That(inward.MaybeNotClosedSolid).IsEqualTo(uncertain);
        await Assert.That(BrepStitcher.OrientTrimmedSurfaces(pair, unifyOnly: true).MaybeNotClosedSolid).IsFalse();
    }

    [Test]
    public async Task Should_leave_an_isolated_sheet_inconclusive_and_orient_a_round_sheet()
    {
        var plane = BrepPrimitives.CreatePlanarRectangle(default, 2, 3);
        await Assert.That(BrepStitcher.OrientTrimmedSurfaces(plane).MaybeNotClosedSolid).IsTrue();
        var sphere = BrepPrimitives.CreateSphere(default, 2);
        await Assert.That(BrepStitcher.OrientTrimmedSurfaces(sphere).MaybeNotClosedSolid).IsFalse();
        var sheet = BrepPrimitives.CreateSurfaceSheet(sphere.GetFace(new(0)).Surface);
        await Assert.That(BrepStitcher.OrientTrimmedSurfaces(sheet).MaybeNotClosedSolid).IsFalse();
    }
}
