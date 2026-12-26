// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// kernel-solidcore/src/surface_extend.rs::one_face selects Continuation::Ruled for Tangent.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class SheetTangentRunParityTests
{
    [Test]
    [Arguments(true)]
    [Arguments(false)]
    public async Task Should_continue_the_end_tangent_on_a_parabolic_prism(bool feature)
    {
        var surface = new BSplineSurface(2, 1,
            [new(0, 0, 0), new(0, 3, 0), new(1, 0, 0), new(1, 3, 0), new(2, 0, 1), new(2, 3, 1)],
            [0, 0, 0, 1, 1, 1], [0, 0, 1, 1]);
        var sheet = BrepPrimitives.CreateSurfaceSheet(surface);
        var edge = new BrepEdgeId(1);
        var result = feature ? sheet.ExtendSheetFeature(edge, Math.Sqrt(2), SheetExtensionMode.Tangent).Result
            : sheet.ExtendSheet(edge, Math.Sqrt(2), CertifiedSurfaceContinuation.Ruled);
        if (feature)
        {
            var record = BrepConverter.ToRecordWithRadialUses(sheet);
            var host = BrepOperations.ExtendSheetFeature(record, edge, Math.Sqrt(2), SheetExtensionMode.Tangent);
            await Assert.That(host.Result.Status).IsEqualTo(result.Status);
            await Assert.That(host.Result.ReturnCheck == result.ReturnCheck).IsTrue();
            await Assert.That(host.Result.ReturnCheck.HasValue).IsTrue();
            await Assert.That(() => sheet.ExtendSheetFeature(edge, 1, (SheetExtensionMode)30))
                .Throws<ArgumentOutOfRangeException>();
        }
        var grown = result.Body ?? throw new InvalidOperationException("Missing sheet.");
        var support = grown.GetFace(new(0)).Surface;
        // S(u,v) = (2u, 3v, u²). The straight tangent from (2,1) has X - Z = 1.
        for (var i = 1; i <= 8; i++)
        {
            var u = double.Lerp(1, support.DomainU.End, i / 8d);
            var p = support.Evaluate(u, .5);
            await Assert.That(p.X - p.Z).IsEqualTo(1d).Within(1e-9);
            await Assert.That(p.Y).IsEqualTo(1.5).Within(1e-12);
        }
        var tip = support.Evaluate(support.DomainU.End, .5);
        await Assert.That(tip.X).IsEqualTo(3d).Within(1e-7);
        await Assert.That(tip.Z).IsEqualTo(2d).Within(1e-7);
        await Assert.That(sheet.GetFace(new(0)).Surface.DomainU.End).IsEqualTo(1d);
    }
}
