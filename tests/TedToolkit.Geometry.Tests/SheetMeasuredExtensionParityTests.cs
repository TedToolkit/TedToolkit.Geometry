// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays solidcore-ops/src/extend.rs::all_along and its middle-only note.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class SheetMeasuredExtensionParityTests
{
    [Test]
    public async Task Should_preserve_the_midpoint_body_and_explain_an_unmeasurably_small_offset()
    {
        const double distance = .0005;
        var (sheet, edge) = Loft(true, .001);
        var fallback = sheet.ExtendSheetMeasured(edge, distance);
        var middle = sheet.ExtendSheetMeasured(edge, distance, SheetExtensionMeasure.AtMiddle);
        await Assert.That(fallback.Result.Status).IsEqualTo(CertifiedSurfaceExtensionStatus.Extended);
        await Assert.That(fallback.MiddleOnly?.Reason == SheetExtensionFallback.BelowTolerance).IsTrue();
        await Assert.That(fallback.MiddleOnly?.UniformUpTo).IsNull();
        await Assert.That(middle.MiddleOnly).IsNull();
        var first = fallback.Result.Body!.GetFace(new(0)).Surface;
        var second = middle.Result.Body!.GetFace(new(0)).Surface;
        await Assert.That(first.ActiveSurfaceBounds).IsEqualTo(second.ActiveSurfaceBounds);
        var identical = first.ControlPoints.SequenceEqual(second.ControlPoints);
        await Assert.That(identical).IsTrue();
    }

    [Test]
    public async Task Should_use_the_shared_distance_proof_and_propagate_cancellation()
    {
        var (sheet, edge) = Loft(false, 1e-6);
        var result = sheet.ExtendSheetMeasured(edge, .5);
        await Assert.That(result.Result.Status).IsEqualTo(CertifiedSurfaceExtensionStatus.Extended);
        await Assert.That(result.MiddleOnly).IsNull();
        var tiny = sheet.ExtendSheetMeasured(edge, .0005);
        await Assert.That(tiny.MiddleOnly).IsNull();
        await Assert.That(() => sheet.ExtendSheetMeasured(edge, 0)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => sheet.ExtendSheetMeasured(edge, .5, (SheetExtensionMeasure)12)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => sheet.ExtendSheetMeasured(edge, .5, cancellationToken: new(true)))
            .Throws<OperationCanceledException>();
    }

    [Test]
    public async Task Should_report_the_same_tolerance_fallback_on_the_record_route()
    {
        var (sheet, edge) = Loft(true, .001);
        var source = BrepConverter.ToRecordWithRadialUses(sheet);
        var all = BrepOperations.ExtendSheetMeasured(source, edge, .0005);
        var middle = BrepOperations.ExtendSheetMeasured(source, edge, .0005, SheetExtensionMeasure.AtMiddle);
        await Assert.That(all.MiddleOnly?.Reason == SheetExtensionFallback.BelowTolerance).IsTrue();
        await Assert.That(all.Result.UnprovedMovedPieces).IsEqualTo(0);
        await Assert.That(middle.MiddleOnly).IsNull();
        var saved = all.Result.Body ?? throw new InvalidOperationException("Missing fallback body.");
        saved.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(BrepConverter.ToKernel(saved).IsOrientedSheet).IsTrue();
        await Assert.That(BrepOperations.ExtendSheet(source, edge, .0005).Status).IsEqualTo(all.Result.Status);
    }

    private static (Brep Sheet, BrepEdgeId Edge) Loft(bool varying, double tolerance)
    {
        var spline = new BSplineSurface(2, 1,
            [new(0, 0, 0), new(0, 0, 1), new(.5, 0, 0), new(.5, 0, 1), new(1, 1, 0), new(1, varying ? 2 : 1, 1)],
            [0, 0, 0, 1, 1, 1], [0, 0, 1, 1]);
        var sheet = BrepPrimitives.CreateSurfaceSheet(spline, null, tolerance);
        var pick = spline.Evaluate(1, .5);
        var edge = Enumerable.Range(0, sheet.Edges.Length).Select(i => new BrepEdgeId(i))
            .Single(id => sheet.ClosestPointOnEdge(id, pick) is { Distance: < 1e-8 });
        return (sheet, edge);
    }
}
