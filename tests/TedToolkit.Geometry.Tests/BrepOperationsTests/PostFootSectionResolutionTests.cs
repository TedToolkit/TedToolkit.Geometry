// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays blend.rs::post_foot_blends_do_not_report_a_fit_below_section_resolution.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class PostFootSectionResolutionTests
{
    [Test]
    [Arguments(8.5d)]
    [Arguments(9d)]
    public async Task Should_report_the_original_coarse_round_section_as_too_small(double asked)
    {
        var (input, stock) = ReadStock(1);
        await CheckSolid(stock);
        var snapshot = JsonSerializer.Serialize(input);
        await Assert.That(stock.Tolerance).IsEqualTo(1d);
        await Assert.That(stock.GetVolume(1e-9)).IsEqualTo(12900d).Within(3e-9);
        foreach (var guides in BothOrders(stock))
        {
            var ordered = guides.Select(id => new BrepEdgeRound(id, asked)).ToArray();
            await Assert.That(stock.TryReadPostFootSectionResolution(ordered[0], ordered[1], BrepBlendRunOutKind.Round,
                5e-7, default, out var measured)).IsTrue();
            await Assert.That((measured.PhysicalWidth, measured.Zone)).IsEqualTo((5d, 1d));
            await Assert.That(BrepOperations.TryRoundSelectedEdgesWithRefusal(input, ordered, out var result, out var faces, out var refusal))
                .IsFalse();
            await Assert.That(result).IsNull();
            await Assert.That(faces.IsEmpty).IsTrue();
            if (refusal is not BrepSelectedRoundRefusal.RoundTooSmall tooSmall)
                throw new InvalidOperationException("The source cannot form a round at the physical support width.");
            await Assert.That(tooSmall.Details.Edge).IsEqualTo(guides.MinBy(edge => edge.Index));
            await Assert.That(tooSmall.Details.Edge).IsEqualTo(measured.Edge);
            await Assert.That(measured.RoundRefusal.HasValue && measured.RoundRefusal.Value == tooSmall.Details).IsTrue();
            await Assert.That(tooSmall.Details.TurnRadians).IsEqualTo(Math.PI / 2).Within(1e-12);
            await Assert.That(tooSmall.Details.Tolerance).IsEqualTo(1d);
            var chord = 8 * 1.000001 / Math.Sqrt(2);
            var sagitta = 1 / (Math.Sqrt(2) - 1);
            await Assert.That(tooSmall.Details.SmallestRadius).IsEqualTo(Math.Max(chord, sagitta)).Within(1e-12);
            await Assert.That(5d < tooSmall.Details.SmallestRadius && tooSmall.Details.SmallestRadius < asked).IsTrue();
            await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(snapshot);
        }
    }

    [Test]
    [Arguments(6d)]
    [Arguments(9d)]
    public async Task Should_report_the_original_coarse_chamfer_section_without_a_usable_retry(double asked)
    {
        var (input, stock) = ReadStock(1);
        await CheckSolid(stock);
        var snapshot = JsonSerializer.Serialize(input);
        foreach (var guides in BothOrders(stock))
        {
            await Assert.That(stock.TryReadPostFootSectionResolution(new(guides[0], asked), new(guides[1], asked),
                BrepBlendRunOutKind.Chamfer, 5e-7, default, out var measured)).IsTrue();
            await Assert.That(measured.RoundRefusal).IsNull();
            await Assert.That(BrepOperations.TryBlendRunOutWithRefusal(input, guides, BrepBlendRunOutKind.Chamfer, [asked, asked],
                out var noRetry, out var noRetryFaces, out var legacy)).IsFalse();
            await Assert.That(noRetry).IsNull();
            await Assert.That(noRetryFaces.IsEmpty).IsTrue();
            await Assert.That(legacy).IsNull();
            await Assert.That(BrepOperations.TryBlendRunOutWithDiagnostics(input, guides, BrepBlendRunOutKind.Chamfer, [asked, asked],
                out var result, out var faces, out var refusal)).IsFalse();
            await Assert.That(result).IsNull();
            await Assert.That(faces.IsEmpty).IsTrue();
            if (refusal is not BrepBlendRunOutRefusal.ChamferSectionBelowResolution small)
                throw new InvalidOperationException("The measured original width is below the chamfer's section resolution.");
            await Assert.That(small.Edge).IsEqualTo(guides.MinBy(edge => edge.Index));
            await Assert.That((small.Edge, small.SectionSize, small.Tolerance)).IsEqualTo((measured.Edge, 5d, 1d));
            await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(snapshot);
        }
    }

    [Test]
    public async Task Should_report_the_other_guide_when_its_original_local_zone_precludes_the_common_width()
    {
        var (baseline, original) = ReadStock(.01);
        var local = Pick(original, new(10, 5, 4));
        var limiting = Pick(original, new(5, 10, 4));
        var input = baseline with { Edges = baseline.Edges.SetItem(local.Index, baseline.Edges[local.Index] with { Tolerance = 2.5 }) };
        var stock = ReadStrict(input);
        await CheckSolid(stock);
        var snapshot = JsonSerializer.Serialize(input);
        foreach (var guides in BothOrders(stock))
        {
            var rounds = guides.Select(edge => new BrepEdgeRound(edge, 9d)).ToArray();
            await Assert.That(stock.TryReadPostFootSectionResolution(rounds[0], rounds[1], BrepBlendRunOutKind.Round,
                5e-7, default, out var measured)).IsTrue();
            await Assert.That((measured.Edge, measured.PhysicalWidth, measured.Zone)).IsEqualTo((local, 5d, 2.5));
            await Assert.That(BrepOperations.TryRoundSelectedEdgesWithRefusal(input, rounds,
                out var result, out var faces, out var refusal)).IsFalse();
            await Assert.That(result).IsNull();
            await Assert.That(faces.IsEmpty).IsTrue();
            if (refusal is not BrepSelectedRoundRefusal.RoundTooSmall tooSmall)
                throw new InvalidOperationException("The checked pair's larger local zone precludes the physically limited section.");
            await Assert.That(tooSmall.Details.Edge).IsEqualTo(local);
            await Assert.That(tooSmall.Details.Tolerance).IsEqualTo(2.5);
            await Assert.That(tooSmall.Details.SmallestRadius).IsEqualTo(2.5 / (Math.Sqrt(2) - 1)).Within(1e-12);
            await Assert.That(measured.RoundRefusal.HasValue && measured.RoundRefusal.Value == tooSmall.Details).IsTrue();

            await Assert.That(BrepOperations.TryBlendRunOutWithDiagnostics(input, guides, BrepBlendRunOutKind.Chamfer,
                [9d, 9d], out var chamfer, out var chamferFaces, out var chamferRefusal)).IsFalse();
            await Assert.That(chamfer).IsNull();
            await Assert.That(chamferFaces.IsEmpty).IsTrue();
            if (chamferRefusal is not BrepBlendRunOutRefusal.SeparateEndChamferFit fit)
                throw new InvalidOperationException("The independently verified chamfer retains a usable limit at the body zone.");
            await Assert.That((fit.Details.Edge, fit.Details.RetrySetback)).IsEqualTo((limiting, 5d));
            await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(snapshot);
        }
    }

    [Test]
    public async Task Should_prioritize_the_unusable_section_over_a_legacy_retry_on_the_wider_post()
    {
        const double width = 20;
        var (input, stock) = ReadStock(1, width);
        await CheckSolid(stock);
        var snapshot = JsonSerializer.Serialize(input);
        foreach (var guides in BothOrders(stock, width))
        {
            await Assert.That(BrepOperations.TryBlendRunOutWithRefusal(input, guides, BrepBlendRunOutKind.Chamfer,
                [9d, 9d], out var legacyResult, out var legacyFaces, out var legacy)).IsFalse();
            await Assert.That(legacyResult).IsNull();
            await Assert.That(legacyFaces.IsEmpty).IsTrue();
            if (legacy is not { } fit)
                throw new InvalidOperationException("The legacy result still exposes its original retry contract.");
            await Assert.That(fit.RetrySetback).IsEqualTo(5d);

            await Assert.That(BrepOperations.TryBlendRunOutWithDiagnostics(input, guides, BrepBlendRunOutKind.Chamfer,
                [9d, 9d], out var result, out var faces, out var diagnostic)).IsFalse();
            await Assert.That(result).IsNull();
            await Assert.That(faces.IsEmpty).IsTrue();
            if (diagnostic is not BrepBlendRunOutRefusal.ChamferSectionBelowResolution small)
                throw new InvalidOperationException("The ordinary support has a measured section below the actual chamfer resolution.");
            await Assert.That((small.Edge, small.SectionSize, small.Tolerance))
                .IsEqualTo((guides.MinBy(edge => edge.Index), 5d, 1d));
            await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(snapshot);
        }
    }

    [Test]
    public async Task Should_keep_the_same_original_support_limit_usable_at_the_normal_model_zone()
    {
        var (input, stock) = ReadStock(1e-5);
        await CheckSolid(stock);
        var snapshot = JsonSerializer.Serialize(input);
        foreach (var guides in BothOrders(stock))
        {
            var a = new BrepEdgeRound(guides[0], 9);
            var b = new BrepEdgeRound(guides[1], 9);
            await Assert.That(stock.TryReadPostFootSectionResolution(a, b, BrepBlendRunOutKind.Round, 5e-7, default, out _)).IsFalse();
            await Assert.That(stock.TryReadPostFootSectionResolution(a, b, BrepBlendRunOutKind.Chamfer, 5e-7, default, out _)).IsFalse();
            await Assert.That(BrepOperations.TryRoundSelectedEdgesWithRefusal(input, [a, b], out _, out _, out var why)).IsFalse();
            if (why is not BrepSelectedRoundRefusal.SeparateEndRailLeavesFace radius)
                throw new InvalidOperationException("The physical support remains a usable round limit at the ordinary zone.");
            await Assert.That(radius.FitRadius).IsEqualTo(5d);
            await Assert.That(BrepOperations.TryRoundSelectedEdgesWithRefusal(input,
                [new(guides[0], radius.FitRadius), new(guides[1], radius.FitRadius)], out var rounded, out var roundFaces, out var roundRefusal))
                .IsTrue();
            await Assert.That(roundRefusal).IsNull();
            await Assert.That(roundFaces.Length).IsEqualTo(2);
            await CheckSolid(ReadPortable(rounded));

            await Assert.That(BrepOperations.TryBlendRunOutWithDiagnostics(input, guides, BrepBlendRunOutKind.Chamfer, [9d, 9d],
                out _, out _, out var detail)).IsFalse();
            if (detail is not BrepBlendRunOutRefusal.SeparateEndChamferFit fit)
                throw new InvalidOperationException("The measured chamfer support must still yield a usable retry at the ordinary zone.");
            var setback = fit.Details.RetrySetback;
            await Assert.That(setback).IsEqualTo(5d);
            await Assert.That(BrepOperations.TryBlendRunOutWithDiagnostics(input, guides, BrepBlendRunOutKind.Chamfer, [setback, setback],
                out var chamfered, out var chamferFaces, out var chamferRefusal)).IsTrue();
            await Assert.That(chamferRefusal).IsNull();
            await Assert.That(chamferFaces.Length).IsEqualTo(2);
            await CheckSolid(ReadPortable(chamfered));
            await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(snapshot);
        }
    }

    private static Brep ReadPortable(BrepRecord? result) =>
        ReadStrict(JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(result)) ??
            throw new InvalidOperationException("Expected a strict portable result at the measured usable size."));

    private static (BrepRecord Record, Brep Stock) ReadStock(double tolerance, double width = 10)
    {
        static Brep Box(Vector3d origin, double x, double y, double z) =>
            BrepPrimitives.CreateBox(Frame3d.Identity.Translate(origin), x, y, z);
        var post = Brep.Boolean(Box(default, 50, 50, 4), Box(new(0, 0, 4), width, width, 30), BrepBooleanOperation.Union);
        var cut = Brep.Boolean(post, Box(new(width, width, -1), 5, 5, 6), BrepBooleanOperation.Difference);
        var input = BrepConverter.ToRecordWithRadialUses(cut) with { Tolerance = tolerance };
        return (input, ReadStrict(input));
    }

    private static Brep ReadStrict(BrepRecord source)
    {
        BrepConverter.ValidateRecord(source);
        source.ValidateTopology(requireMatchingTrimParameters: true);
        return BrepConverter.ToKernel(source, validateTopology: true);
    }

    private static async Task CheckSolid(Brep stock)
    {
        await Assert.That(stock.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(stock.CheckOutwardSolid().IsOutward).IsTrue();
    }

    private static BrepEdgeId[][] BothOrders(Brep stock, double width = 10)
    {
        var a = Pick(stock, new(width, width / 2, 4));
        var b = Pick(stock, new(width / 2, width, 4));
        return [[a, b], [b, a]];
    }

    private static BrepEdgeId Pick(Brep stock, Point3d point) => stock.ClosestEdgeTo(point)?.Edge ??
        throw new InvalidOperationException("The original guide must remain selectable.");
}
