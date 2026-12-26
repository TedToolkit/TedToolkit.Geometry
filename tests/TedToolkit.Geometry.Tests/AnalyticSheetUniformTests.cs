// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-kernel/src/surface/extend/tests.rs::distance_is_uniform_on_every_kind_and_side
// and the measurement choice of solidcore-ops/src/extend.rs::{one_face,all_along}.

namespace TedToolkit.Geometry.Tests;

internal sealed class AnalyticSheetUniformTests
{
    // Side numbers follow the physical arc and generator in the original
    // positive loop. A transposed chart exchanges U and V while retaining IDs.
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_recognize_the_cylinder_in_both_directions_and_the_cone_only_along_its_lines(bool swap)
    {
        var cylinder = Wall(new CylinderFaceLabel(Frame3d.Identity, 2), swap);
        var cone = Wall(new ConeFaceLabel(Frame3d.Identity, 2, -Math.PI / 4), swap);
        foreach (var edge in new[] { 1, 2 })
        {
            foreach (var how in Modes)
            {
                await Check(cylinder, edge, how, uniform: true);
                await Check(cone, edge, how, uniform: edge == 2);
            }
        }
    }

    [Test]
    [Arguments(false, false)]
    [Arguments(false, true)]
    [Arguments(true, false)]
    [Arguments(true, true)]
    public async Task Should_prove_only_a_natural_meridian_of_a_sphere_or_ring_torus(bool torus, bool swap)
    {
        IBrepFaceLabel label = torus
            ? new TorusFaceLabel(Frame3d.Identity, 5, 1, 0)
            : new SphereFaceLabel(Frame3d.Identity, 2);
        var wall = Wall(label, swap);
        foreach (var how in Modes)
            await Check(wall, 2, how, uniform: how == CertifiedSurfaceContinuation.Natural);
        await Check(wall, 1, CertifiedSurfaceContinuation.Natural, uniform: false);
    }

    [Test]
    public async Task Should_keep_the_explicit_middle_choice_independent_of_the_whole_side_test()
    {
        var cone = Wall(new ConeFaceLabel(Frame3d.Identity, 2, -Math.PI / 4), false);
        var measured = cone.ExtendSheetMeasured(new(1), .025, SheetExtensionMeasure.AtMiddle);
        await Assert.That(measured.Result.Status).IsEqualTo(CertifiedSurfaceExtensionStatus.Extended);
        await Assert.That(measured.MiddleOnly).IsNull();
        await Assert.That(() => cone.ExtendSheetMeasured(new(1), .025,
            continuation: (CertifiedSurfaceContinuation)31)).Throws<ArgumentOutOfRangeException>();
    }

    [Test]
    [Arguments(0d, true)]
    [Arguments(.5d, false)]
    [Arguments(1e-15, false)]
    public async Task Should_test_the_exact_profile_legs_before_translation(double skew, bool uniform)
    {
        var profile = new BSplineCurve(2, [new(0, 0, 0), new(.5, 0, 0), new(1, 1, 0)], [0, 0, 0, 1, 1, 1]);
        var sweep = new LinearExtrusionSurface3d(profile, new(skew, 0, 2));
        var mapped = sweep.ToMappedSplineForm(new(0, 0, 1, 1));
        var wall = BrepPrimitives.CreateSurfaceSheetCore(mapped.Spline, null, mapped.FaceLabel,
            Brep.DefaultTolerance, false, null, out _);
        foreach (var edge in new[] { 1, 2 })
            await Check(wall, edge, CertifiedSurfaceContinuation.Natural, uniform);
    }

    private static readonly CertifiedSurfaceContinuation[] Modes =
        [CertifiedSurfaceContinuation.Natural, CertifiedSurfaceContinuation.Tangent, CertifiedSurfaceContinuation.Curvature];

    private static Brep Wall(IBrepFaceLabel label, bool swap)
    {
        var box = label is CylinderFaceLabel or ConeFaceLabel ? new Bounds2d(0, 0, Math.PI / 2, 1)
            : new(0, -Math.PI / 6, Math.PI / 2, Math.PI / 6);
        var body = BrepPrimitives.CreateSurfaceSheet(SurfaceSplineForm.CreateOnOwnArcs(label, box));
        return swap ? BrepStitcher.FlipFaces(body, [new(0)]) : body;
    }

    private static async Task Check(Brep source, int edgeIndex, CertifiedSurfaceContinuation continuation, bool uniform)
    {
        var edge = new BrepEdgeId(edgeIndex);
        var measured = source.ExtendSheetMeasured(edge, .025, continuation: continuation);
        await Assert.That(measured.Result.Status).IsEqualTo(CertifiedSurfaceExtensionStatus.Extended);
        var body = measured.Result.Body ?? throw new InvalidOperationException("Missing continued face.");
        await Assert.That(body.CheckTopology().Length).IsEqualTo(0);
        if (uniform)
            await Assert.That(measured.MiddleOnly).IsNull();
        else
            await Assert.That(measured.MiddleOnly?.Reason == SheetExtensionFallback.TrimUnsupported).IsTrue();
    }
}
