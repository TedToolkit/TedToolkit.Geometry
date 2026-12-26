// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-FileCopyrightText: Copyright (c) 2026 SolidCraft contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts kernel-solidcore/src/surface_extend.rs::a_hooked_sheet_run_back_through_itself_is_never_passed_in_silence
// and a_self_crossing_check_that_cannot_be_made_says_so (#34728).

namespace TedToolkit.Geometry.Tests;

internal sealed class SheetContinuationOverlapParityTests
{
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_separate_the_short_hook_and_report_the_unresolved_cut_on_the_long_hook(
        bool feature)
    {
        var source = BrepPrimitives.CreateSurfaceSheet(Hook());
        var edge = new BrepEdgeId(1);
        var continuation = feature ? CertifiedSurfaceContinuation.Tangent : CertifiedSurfaceContinuation.Ruled;
        var shortRun = Grow(3);
        var longRun = Grow(10);
        if (feature)
        {
            await Assert.That(shortRun.ReturnCheck == SheetExtensionReturnStatus.Clear).IsTrue();
            await Assert.That(longRun.ReturnCheck == SheetExtensionReturnStatus.SelfCrossingUnchecked).IsTrue();
        }
        else
        {
            await Assert.That(shortRun.ReturnCheck).IsNull();
            await Assert.That(longRun.ReturnCheck).IsNull();
        }
        await Assert.That(source.CheckSheetExtensionReturn(edge, shortRun, continuation))
            .IsEqualTo(SheetExtensionReturnStatus.Clear);
        await Assert.That(source.CheckSheetExtensionReturn(edge, longRun, continuation))
            .IsEqualTo(SheetExtensionReturnStatus.SelfCrossingUnchecked);

        // Check the added geometry independently of the verdict. The edge at
        // (4,6,z) extends straight down. The hook recrosses x=4 at y about .383.
        await CheckEnd(shortRun, 3);
        await CheckEnd(longRun, -4);
        var at = source.GetFace(new(0)).NurbsForm.Evaluate(.1081, .5);
        await Assert.That(at.X).IsEqualTo(4d).Within(.001);
        await Assert.That(at.Y).IsEqualTo(.383).Within(.001);

        BrepSheetExtension Grow(double distance) => feature
            ? source.ExtendSheetFeature(edge, distance, SheetExtensionMode.Tangent).Result
            : source.ExtendSheet(edge, distance, CertifiedSurfaceContinuation.Ruled);

        static async Task CheckEnd(BrepSheetExtension extension, double height)
        {
            await Assert.That(extension.Status).IsEqualTo(CertifiedSurfaceExtensionStatus.Extended);
            var body = extension.Body ?? throw new InvalidOperationException("Missing proposed continuation.");
            await Assert.That(body.Faces.Length).IsEqualTo(1);
            var support = body.GetFace(new(0)).NurbsForm;
            var end = support.Evaluate(support.DomainU.End, .5);
            await Assert.That(end.X).IsEqualTo(4d).Within(1e-6);
            await Assert.That(end.Y).IsEqualTo(height).Within(1e-6);
            await Assert.That(end.Z).IsEqualTo(10d).Within(1e-6);
        }
    }

    [Test]
    public async Task Should_distinguish_a_transverse_piecewise_linear_cut_from_one_at_the_original_boundary()
    {
        var source = BrepPrimitives.CreateSurfaceSheet(Prism([new(0, 0), new(8, 0), new(4, 10), new(4, 6)]));
        var edge = new BrepEdgeId(1);
        await Assert.That(Check(4)).IsEqualTo(SheetExtensionReturnStatus.Clear);
        await Assert.That(Check(-4)).IsEqualTo(SheetExtensionReturnStatus.Crossing);

        var refused = source.ExtendSheetFeature(edge, 10, SheetExtensionMode.Tangent).Result;
        await Assert.That(refused.Status).IsEqualTo(CertifiedSurfaceExtensionStatus.CrossesSource);
        await Assert.That(refused.Body).IsNull();
        await Assert.That(refused.ReturnCheck == SheetExtensionReturnStatus.Crossing).IsTrue();

        var touchesEnd = BrepPrimitives.CreateSurfaceSheet(Prism([new(4, 0), new(8, 0), new(4, 10), new(4, 6)]));
        var returned = Candidate(4);
        await Assert.That(touchesEnd.CheckSheetExtensionReturn(edge, returned, CertifiedSurfaceContinuation.Tangent))
            .IsEqualTo(SheetExtensionReturnStatus.SelfCrossingUnchecked);

        SheetExtensionReturnStatus Check(double y) => source.CheckSheetExtensionReturn(edge, Candidate(0, y),
            CertifiedSurfaceContinuation.Tangent);

        static BrepSheetExtension Candidate(double start, double end = -4) =>
            new(CertifiedSurfaceExtensionStatus.Extended,
                BrepPrimitives.CreateSurfaceSheet(Prism([new(start, 0), new(8, 0), new(4, 10), new(4, 6), new(4, end)])));
    }

    [Test]
    public async Task Should_keep_a_refusal_or_a_changed_source_unchecked_and_honor_cancellation()
    {
        var body = BrepPrimitives.CreateSurfaceSheet(Hook());
        var edge = new BrepEdgeId(1);
        var failed = new BrepSheetExtension(CertifiedSurfaceExtensionStatus.DistanceNotCertified);
        await Assert.That(body.CheckSheetExtensionReturn(edge, failed)).IsEqualTo(SheetExtensionReturnStatus.SelfCrossingUnchecked);
        var wrong = BrepPrimitives.CreateSurfaceSheet(Hook(14)).ExtendSheet(edge, 3, CertifiedSurfaceContinuation.Tangent);
        await Assert.That(body.CheckSheetExtensionReturn(edge, wrong)).IsEqualTo(SheetExtensionReturnStatus.SelfCrossingUnchecked);
        await Assert.That(() => body.CheckSheetExtensionReturn(edge, failed, cancellationToken: new(true)))
            .Throws<OperationCanceledException>();
    }

    private static BSplineSurface Hook(double reach = 15) => new(3, 1,
        [default, new(0, 0, 20), new(reach, 0, 0), new(reach, 0, 20),
            new(4, 12, 0), new(4, 12, 20), new(4, 6, 0), new(4, 6, 20)],
        [0, 0, 0, 0, 1, 1, 1, 1], [0, 0, 1, 1]);

    private static BSplineSurface Prism(Point2d[] profile)
    {
        var net = new List<Point3d>();
        foreach (var p in profile)
        {
            net.Add(new(p.X, p.Y, 0));
            net.Add(new(p.X, p.Y, 20));
        }
        return new(1, 1, net.ToArray(), [0, .. Enumerable.Range(0, profile.Length).Select(i => (double)i), profile.Length - 1],
            [0, 0, 1, 1]);
    }
}
