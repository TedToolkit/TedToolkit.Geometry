// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.Text.Json;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class ThreadCatalogueSpanFitRecordTests
{
    private const string FitFixture = "thread_catalogue_fit";
    private const string FitOverride = "TEDTOOLKIT_THREAD_CATALOGUE_FIT_REFERENCE";
    private const string DesignationFixture = "thread_catalogue_designations";
    private const string DesignationOverride = "TEDTOOLKIT_THREAD_CATALOGUE_DESIGNATIONS_REFERENCE";

    /// <summary>Returns the same basic radii as the pinned dimensions and section-based span witnesses.</summary>
    [Test]
    [Arguments("IsoMetricCoarse")]
    [Arguments("Knuckle")]
    [Arguments("Npt")]
    [Arguments("Square")]
    public async Task Should_return_the_pinned_radii_on_both_thread_sides(string group)
    {
        var (native, _) = await SolidCoreReference.ReadRecord(FitFixture, FitOverride, group);
        foreach (var row in native.EnumerateArray())
        {
            var designation = row[0].GetString();
            await CheckSpan(designation, ThreadSideRecord.External, row[1]);
            await CheckSpan(designation, ThreadSideRecord.Internal, row[2]);
        }

        static async Task CheckSpan(string? designation, ThreadSideRecord side, JsonElement expected)
        {
            var resolved = ThreadCatalogueOperations.TryGetSpan(designation, side, out var span, out var refusal);
            await Assert.That(resolved).IsTrue().Because($"{designation} {side}");
            await Assert.That(span.InnerMillimetres).IsEqualTo(expected[0].GetDouble()).Within(1e-10);
            await Assert.That(span.OuterMillimetres).IsEqualTo(expected[1].GetDouble()).Within(1e-10);
            await Assert.That(refusal).IsEqualTo(default(ThreadCatalogueRefusalRecord));
        }
    }

    /// <summary>Distinguishes a resolved designation that is unsuitable for the face from a designation refusal.</summary>
    [Test]
    [Arguments("metric-at-major")]
    [Arguments("metric-outside-shaft")]
    [Arguments("metric-border-hole")]
    [Arguments("metric-outside-hole")]
    [Arguments("npt-face")]
    [Arguments("custom-face")]
    [Arguments("custom-away")]
    [Arguments("thread-nan-face")]
    public async Task Should_complete_a_fit_check_with_the_pinned_boolean(string key)
    {
        var (native, _) = await SolidCoreReference.ReadRecord(FitFixture, FitOverride, key);
        var side = Enum.Parse<ThreadSideRecord>(native.GetProperty("side").GetString()!);
        var diameter = native.GetProperty("diameter");
        var resolved = ThreadCatalogueOperations.TryCheckFit(native.GetProperty("designation").GetString(), side,
            diameter.ValueKind == JsonValueKind.Null ? double.NaN : diameter.GetDouble(), out var fits, out var refusal);

        await Assert.That(resolved).IsTrue();
        await Assert.That(fits).IsEqualTo(native.GetProperty("result").GetBoolean());
        await Assert.That(refusal).IsEqualTo(default(ThreadCatalogueRefusalRecord));
    }

    /// <summary>Preserves the strict designation diagnostic before an invalid side or unmeasurable diameter is considered.</summary>
    [Test]
    [Arguments("metric-invalid-class")]
    [Arguments("metric-repeat-class")]
    [Arguments("unified-symbol-mismatch")]
    public async Task Should_preserve_the_written_designation_diagnostic(string key)
    {
        var (native, _) = await SolidCoreReference.ReadRecord(DesignationFixture, DesignationOverride, key);
        var designation = native.GetProperty("text").GetString();
        var written = native.GetProperty("written");
        var kind = Enum.Parse<ThreadCatalogueRefusalKindRecord>(written[0].GetString()!);
        var refusal = kind == ThreadCatalogueRefusalKindRecord.SymbolMismatch
            ? new ThreadCatalogueRefusalRecord(kind, null, Enum.Parse<ThreadItemRecord>(written[1].GetString()!), written[2].GetString())
            : new ThreadCatalogueRefusalRecord(kind, written[1].GetString(), null, null);

        await Assert.That(ThreadCatalogueOperations.TryGetSpan(designation, (ThreadSideRecord)255, out var span, out var spanRefusal)).IsFalse();
        await Assert.That(span).IsEqualTo(default((double, double)));
        await Assert.That(spanRefusal).IsEqualTo(refusal);
        await Assert.That(ThreadCatalogueOperations.TryCheckFit(designation, ThreadSideRecord.Internal, double.NaN,
            out var fits, out var fitRefusal)).IsFalse();
        await Assert.That(fits).IsFalse();
        await Assert.That(fitRefusal).IsEqualTo(refusal);
    }

    /// <summary>Leaves existing permissive Kernel reads available alongside the strict portable calls.</summary>
    [Test]
    public async Task Should_preserve_existing_kernel_fit_and_span_for_a_permissive_read()
    {
        const string designation = "1/4-20 UNF";
        await Assert.That(ThreadCatalogue.TryGetSpan(designation, ThreadSide.External, out _)).IsTrue();
        await Assert.That(ThreadCatalogue.Fits(designation, 6.35, ThreadSide.External)).IsTrue();
        await Assert.That(ThreadCatalogueOperations.TryCheckFit(designation, ThreadSideRecord.External, 6.35,
            out var fits, out var refusal)).IsFalse();
        await Assert.That(fits).IsFalse();
        await Assert.That(refusal.Kind).IsEqualTo(ThreadCatalogueRefusalKindRecord.SymbolMismatch);
    }

    /// <summary>Reports an unknown managed side after the designation has resolved.</summary>
    [Test]
    public async Task Should_refuse_an_invalid_side_for_a_resolved_designation()
    {
        var unknown = (ThreadSideRecord)255;
        await Assert.That(ThreadCatalogueOperations.TryGetSpan("M8", unknown, out var span, out var spanRefusal)).IsFalse();
        await Assert.That(span).IsEqualTo(default((double, double)));
        await Assert.That(spanRefusal.Kind).IsEqualTo(ThreadCatalogueRefusalKindRecord.Invalid);
        await Assert.That(ThreadCatalogueOperations.TryCheckFit("M8", unknown, double.NaN, out var fits, out var fitRefusal)).IsFalse();
        await Assert.That(fits).IsFalse();
        await Assert.That(fitRefusal).IsEqualTo(spanRefusal);
    }
}
