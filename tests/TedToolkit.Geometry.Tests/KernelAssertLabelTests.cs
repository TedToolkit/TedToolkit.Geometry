// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Checks type dispatch and severity in solidcore/src/geom/assert_array/labels.rs.

namespace TedToolkit.Geometry.Tests;

internal sealed class KernelAssertLabelTests
{
    [Test]
    public async Task Should_dispatch_native_single_and_multiple_list_indices()
    {
        var fallback = KernelAssertLabels.Get(long.MinValue, ulong.MaxValue);
        await Assert.That(fallback.Single()).IsEqualTo(new KernelAssertLabel(KernelAssertCategory.Unknown, "Unknown_Assert",
            "Accessed an Unknown AssertReport_list - error"));
        foreach (long type in new[] { 12084L, 16011L, 12225L })
            await Assert.That(KernelAssertLabels.Get(type, ulong.MaxValue)).IsEqualTo(fallback);
        var circle = KernelAssertLabels.Get(14021, 0);
        await Assert.That(KernelAssertLabels.Get(14021, ulong.MaxValue)).IsEqualTo(circle);
        await Assert.That(circle.Single().Category).IsEqualTo(KernelAssertCategory.Radius);
        await Assert.That(circle.Single().MessageForFile).IsNull();
        await Assert.That(KernelAssertLabels.Get(12084, 1)[0].Name).IsEqualTo("Knots");
        await Assert.That(KernelAssertLabels.Get(16011, 1).Length).IsEqualTo(148);
        await Assert.That(KernelAssertLabels.GetTypeName(14021)).IsEqualTo("SmCircle");
        await Assert.That(KernelAssertLabels.GetTypeName(16011)).IsEqualTo("SmBrep");
        await Assert.That(KernelAssertLabels.GetTypeName(12152)).IsEqualTo("SmDefault");
        await Assert.That(KernelAssertLabels.Get(12152, 0)[0].Category).IsEqualTo(KernelAssertCategory.Cache);
        await Assert.That(KernelAssertLabels.GetTypeName(long.MaxValue)).IsEqualTo("SmDefault");
    }

    [Test]
    public async Task Should_identify_warnings_by_their_exact_check_addresses()
    {
        await Assert.That(KernelAssertLabels.IsWarning(16011, 0, 21)).IsTrue();
        await Assert.That(KernelAssertLabels.Get(16011, 0)[21].Name).IsEqualTo("Suspicious Shell Count");
        await Assert.That(KernelAssertLabels.IsWarning(16011, 1, 147)).IsTrue();
        await Assert.That(KernelAssertLabels.Get(16011, 1)[147].Name).IsEqualTo("Warn Reversed End");
        await Assert.That(KernelAssertLabels.IsWarning(16011, 1, 21)).IsFalse();
        await Assert.That(KernelAssertLabels.IsWarning(16011, 0, 147)).IsFalse();
        await Assert.That(KernelAssertLabels.Get(14033, 0)[5].Message!.Contains("Warning", StringComparison.Ordinal)).IsTrue();
        await Assert.That(KernelAssertLabels.IsWarning(14033, 0, 5)).IsFalse();
    }
}
