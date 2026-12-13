// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.Text.Json;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.ThreadCatalogueOperationsTests;

internal sealed class CustomDesignationDiagnosticTests
{
    private const string Fixture = "custom_threads";
    private const string Override = "TEDTOOLKIT_CUSTOM_THREADS_REFERENCE";

    /// <summary>Preserves the pinned custom pitch diagnostic in each operation that strictly reads the written designation.</summary>
    [Test]
    public async Task Should_return_the_same_structured_refusal_from_strict_operations()
    {
        const string invalid = "Custom Square10x11";
        var (native, _) = await SolidCoreReference.ReadRecord(Fixture, Override, "range-pitch");
        await Assert.That(native.GetProperty("parameter").GetString()).IsEqualTo("pitch");
        var detail = new ThreadGrooveRefusalRecord(
            Enum.Parse<ThreadGrooveRefusalKindRecord>(native.GetProperty("kind").GetString()!),
            "pitchMillimetres", native.GetProperty("value").GetDouble(), native.GetProperty("above").GetDouble(),
            native.GetProperty("up_to").GetDouble());
        var expected = new ThreadCatalogueRefusalRecord(ThreadCatalogueRefusalKindRecord.Refused, null, null, null)
        {
            CustomRefusal = detail,
        };

        await Assert.That(ThreadCatalogue.TryReadDesignation(invalid, out _)).IsFalse();
        await Assert.That(ThreadCatalogue.TryReadDesignationAsWritten(invalid, out _, out var kernel)).IsFalse();
        var legacyKernel = new ThreadDesignationRefusal(ThreadDesignationRefusalKind.Refused);
        var (kind, writtenClass, namedItem, foundThread) = kernel;
        await Assert.That(kind).IsEqualTo(ThreadDesignationRefusalKind.Refused);
        await Assert.That(writtenClass).IsNull();
        await Assert.That(namedItem).IsNull();
        await Assert.That(foundThread).IsNull();
        await Assert.That(kernel).IsEqualTo(legacyKernel);
        await Assert.That(kernel.GetHashCode()).IsEqualTo(legacyKernel.GetHashCode());
        await Assert.That(ThreadCatalogueOperations.TryGetSpan(invalid, ThreadSideRecord.External, out var radii, out var span)).IsFalse();
        await Assert.That(radii).IsEqualTo(default((double, double)));
        await Assert.That(ThreadCatalogueOperations.TryCheckFit(invalid, ThreadSideRecord.External, double.NaN, out var fits, out var fit)).IsFalse();
        await Assert.That(fits).IsFalse();
        await Assert.That(ThreadCatalogueOperations.TryFind(invalid, out var description, out var find)).IsFalse();
        await Assert.That(description).IsNull();
        await Assert.That(ThreadCatalogueOperations.TryGetTapDrills(invalid, out var drills, out var drillRefusal)).IsFalse();
        await Assert.That(drills.IsEmpty).IsTrue();
        await Assert.That(ThreadCatalogueOperations.TryGetGroove(invalid, ThreadSideRecord.External, out _, out var groove)).IsFalse();
        await Assert.That(ThreadCatalogueOperations.TryFormatDesignation(invalid, new string('x', 65), false, out var designation, out var format))
            .IsFalse();
        await Assert.That(designation).IsNull();

        foreach (var actual in new[] { span, fit, find, drillRefusal, groove, format })
            await Assert.That(actual).IsEqualTo(expected);

        var roundTrip = JsonSerializer.Deserialize<ThreadCatalogueRefusalRecord>(JsonSerializer.Serialize(expected));
        await Assert.That(roundTrip).IsEqualTo(expected);
    }

    /// <summary>Resolves a valid pinned square designation in the same strict operations without a diagnostic.</summary>
    [Test]
    public async Task Should_accept_the_pinned_valid_square_designation()
    {
        var (native, _) = await SolidCoreReference.ReadRecord(Fixture, Override, "square");
        var canonical = native.GetProperty("designation").GetString();
        var basic = native.GetProperty("basic");

        await Assert.That(ThreadCatalogueOperations.TryGetSpan(canonical, ThreadSideRecord.Internal, out var radii, out var span)).IsTrue();
        await Assert.That(radii.InnerMillimetres).IsEqualTo(.5 * basic.GetProperty("minor_internal").GetDouble());
        await Assert.That(radii.OuterMillimetres).IsEqualTo(.5 * basic.GetProperty("major_internal").GetDouble());
        await Assert.That(ThreadCatalogueOperations.TryCheckFit(canonical, ThreadSideRecord.External,
            basic.GetProperty("major").GetDouble(), out var fits, out var fit)).IsTrue();
        await Assert.That(fits).IsTrue();
        await Assert.That(ThreadCatalogueOperations.TryFind(canonical, out var description, out var find)).IsTrue();
        await Assert.That(description!.Designation).IsEqualTo(canonical);
        await Assert.That(ThreadCatalogueOperations.TryFormatDesignation(canonical, null, true, out var designation, out var format)).IsTrue();
        await Assert.That(designation).IsEqualTo(canonical + "-LH");
        foreach (var refusal in new[] { span, fit, find, format })
            await Assert.That(refusal).IsEqualTo(default(ThreadCatalogueRefusalRecord));
    }

    /// <summary>Preserves existing positional records and JSON that carries no custom diagnostic.</summary>
    [Test]
    public async Task Should_keep_the_old_shape_without_a_custom_diagnostic()
    {
        var legacy = new ThreadCatalogueRefusalRecord(ThreadCatalogueRefusalKindRecord.SymbolMismatch, null, ThreadItemRecord.Unf, "1/4-20 UNC");
        var (kind, writtenClass, namedItem, found, requestedClass, detail) = legacy;
        await Assert.That(kind).IsEqualTo(ThreadCatalogueRefusalKindRecord.SymbolMismatch);
        await Assert.That(writtenClass).IsNull();
        await Assert.That(namedItem).IsEqualTo((ThreadItemRecord?)ThreadItemRecord.Unf);
        await Assert.That(found).IsEqualTo("1/4-20 UNC");
        await Assert.That(requestedClass).IsNull();
        await Assert.That(detail).IsNull();

        await Assert.That(ThreadCatalogueOperations.TryFind("1/4-20 UNF", out _, out var mismatch)).IsFalse();
        await Assert.That(mismatch).IsEqualTo(legacy);
        await Assert.That(ThreadCatalogueOperations.TryFind("not a designation", out _, out var unknown)).IsFalse();
        await Assert.That(unknown.CustomRefusal).IsNull();
        foreach (var refusal in new[] { legacy, default })
        {
            var json = JsonSerializer.Serialize(refusal);
            using var document = JsonDocument.Parse(json);
            await Assert.That(document.RootElement.TryGetProperty(nameof(ThreadCatalogueRefusalRecord.CustomRefusal), out _)).IsFalse();
            await Assert.That(JsonSerializer.Deserialize<ThreadCatalogueRefusalRecord>(json)).IsEqualTo(refusal);
        }
    }
}
