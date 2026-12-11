// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the repeated Level 2 pointer-pass regression in topology/brep/validation/assert_valid.rs.

namespace TedToolkit.Geometry.Tests;

internal sealed class TopologySnapshotValidationTests
{
    [Test]
    public async Task Should_compare_the_origin_and_every_reading_before_reusing_the_pointer_pass()
    {
        var box = BrepPrimitives.CreateBox(default, 2, 3, 4);
        var edges = box.Edges.ToArray();
        var loops = box.Loops.ToArray();
        var regions = box.Regions.ToArray();
        var shellIds = regions[0].Shells.ToArray();
        regions[0] = new(true, shellIds);
        var body = new Brep(box.Vertices.ToArray(), edges, loops, box.Faces.ToArray(), box.Shells.ToArray(), regions);
        var memo = new BrepValidationMemo();
        var first = memo.Check(body, out _, out var hit);
        await Assert.That(first.IsValid).IsTrue();
        await Assert.That(hit).IsFalse();
        var checkedAgain = memo.Check(body, out _, out hit, BrepValidationLevel.Full);
        await Assert.That(hit).IsTrue();
        var independent = body.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(checkedAgain.GeometryChecked && checkedAgain.Findings.SequenceEqual(independent.Findings)).IsTrue();
        var sibling = body.WithTolerance(.001);
        await Assert.That(memo.Check(sibling, out _, out hit).IsValid && !hit).IsTrue();
        await Assert.That(memo.Check(sibling, out _, out hit).IsValid && hit).IsTrue();
        // WithTolerance shares storage. An edit through the original owner's array must invalidate the reading.
        var original = edges[0];
        edges[0] = original with { EndVertex = new(999) };
        var broken = memo.Check(sibling, out _, out hit);
        await Assert.That(hit || broken.IsValid).IsFalse();
        await Assert.That(broken.TopologyIssues.SequenceEqual(sibling.CheckTopology())).IsTrue();
        edges[0] = original;
        await Assert.That(memo.Check(sibling, out _, out _).IsValid).IsTrue();
        // Nested ownership arrays can also be retained by internal builders.
        shellIds[0] = new(999);
        broken = memo.Check(sibling, out _, out hit);
        await Assert.That(hit || broken.IsValid).IsFalse();
        await Assert.That(broken.TopologyIssues.SequenceEqual(sibling.CheckTopology())).IsTrue();
        using var cancelled = new CancellationTokenSource();
        cancelled.Cancel();
        await Assert.That(() => memo.Check(body, out _, out _, cancellationToken: cancelled.Token)).Throws<OperationCanceledException>();
    }

    [Test]
    public async Task Should_read_a_custom_curve_domain_after_an_earlier_clean_pointer_pass()
    {
        var box = BrepPrimitives.CreateBox(default, 2, 3, 4);
        var edges = box.Edges.ToArray();
        var body = new Brep(box.Vertices.ToArray(), edges, box.Loops.ToArray(), box.Faces.ToArray(),
            box.Shells.ToArray(), box.Regions.ToArray());
        var memo = new BrepValidationMemo();
        await Assert.That(memo.Check(body, out _, out _).IsValid).IsTrue();
        var curve = new VariableDomain(edges[0].Curve) { DomainEnd = edges[0].Interval.Min };
        edges[0] = edges[0] with { Curve = curve };
        var report = memo.Check(body, out _, out var hit);
        await Assert.That(hit).IsFalse();
        await Assert.That(report.TopologyIssues.Any(f => f.Kind == BrepTopologyIssueKind.InvalidDefinition &&
            f.Entity == BrepTopologyEntity.Edge && f.Index == 0)).IsTrue();
    }

    private sealed class VariableDomain(ICurve3d curve) : ICurve3d
    {
        public double DomainStart => curve.DomainStart;
        public double DomainEnd { get; set; } = curve.DomainEnd;
        public CurveDerivatives3d EvaluateJet(double parameter, SplineKnotSide side) => curve.EvaluateJet(parameter, side);
    }
}
