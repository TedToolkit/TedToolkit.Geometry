// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the clean, changed and failed check cases from geom/check_memo.rs.

namespace TedToolkit.Geometry.Tests;

internal sealed class BrepValidationMemoTests
{
    private static Brep Sheet(double width = 2) => BrepPrimitives.CreatePlanarRectangle(
        new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0)), new Bounds2d(0, 0, width, 3));

    [Test]
    public async Task Identical_new_bodies_reuse_only_the_salted_planar_support_check()
    {
        var memo = new BrepValidationMemo();
        var first = Sheet();
        var clean = memo.Check(first, out var reused);
        await Assert.That(clean.Findings.Count).IsEqualTo(0);
        await Assert.That(clean.IsValid).IsTrue();
        await Assert.That(reused).IsEqualTo(0);
        await Assert.That(memo.Count).IsEqualTo(1);
        var later = Sheet();
        await Assert.That(ReferenceEquals(first.Faces[0].NurbsForm, later.Faces[0].NurbsForm)).IsFalse();
        var report = memo.Check(later, out reused);
        await Assert.That(reused).IsEqualTo(1);
        await Assert.That(report.ToleranceGaps?.Passes).IsTrue();
        await Assert.That(report.Findings.SequenceEqual(later.CheckBrep().Findings)).IsTrue();

        foreach (var (body, level, scope) in new[]
        {
            (Sheet(3), BrepValidationLevel.Basic, BrepToleranceScope.Body),
            (later.WithTolerance(2e-5), BrepValidationLevel.Basic, BrepToleranceScope.Body),
            (later, BrepValidationLevel.Full, BrepToleranceScope.Body),
            (later, BrepValidationLevel.Basic, BrepToleranceScope.Stitched),
        })
        {
            var actual = memo.Check(body, out reused, level, scope);
            await Assert.That(reused).IsEqualTo(0);
            await Assert.That(actual.IsValid).IsEqualTo(body.CheckBrep(level, scope).IsValid);
        }
    }

    [Test]
    public async Task A_cached_plane_does_not_hide_damaged_topology_or_changed_edge_geometry()
    {
        var memo = new BrepValidationMemo();
        var sheet = Sheet();
        var edges = sheet.Edges.ToArray();
        var e = edges[0];
        var p = sheet.GetVertex(e.StartVertex!.Value).Point;
        var q = sheet.GetVertex(e.EndVertex!.Value).Point;
        edges[0] = e with { Curve = new LineSegment3d(p.Along(new(0, 0, 1), 2), q) };
        var damaged = new Brep(sheet.Vertices.ToArray(), edges, sheet.Loops.ToArray(), sheet.Faces.ToArray(),
            sheet.Shells.ToArray(), sheet.Regions.ToArray());
        var baseline = damaged.CheckBrep();
        await Assert.That(baseline.IsValid).IsFalse();
        var failed = memo.Check(damaged, out var reused);
        await Assert.That(failed.Findings.SequenceEqual(baseline.Findings)).IsTrue();
        await Assert.That(memo.Count).IsEqualTo(0);
        await Assert.That(memo.Check(sheet, out reused).IsValid).IsTrue();
        failed = memo.Check(damaged, out reused);
        await Assert.That(failed.IsValid).IsFalse();
        await Assert.That(failed.Findings.SequenceEqual(baseline.Findings)).IsTrue();
        var broken = new Brep(sheet.Vertices.ToArray(), sheet.Edges.ToArray(), sheet.Loops.ToArray(), sheet.Faces.ToArray(),
            [], sheet.Regions.ToArray());
        var structural = memo.Check(broken, out reused);
        await Assert.That(structural.TopologyIssues.Count > 0).IsTrue();
        await Assert.That(structural.GeometryChecked).IsFalse();
        await Assert.That(reused).IsEqualTo(0);
    }

    [Test]
    public async Task A_warning_or_cancellation_does_not_publish_new_clean_supports()
    {
        var memo = new BrepValidationMemo();
        var pair = CheckTopologyTests.MakeFacePair(0);
        var faces = pair.Faces.ToArray();
        for (var i = 0; i < faces.Length; i++)
        {
            var old = faces[i];
            var net = old.NurbsForm;
            var corner = net.ActiveSurfaceBounds.Min;
            var (origin, du, dv) = net.EvaluateWithDerivatives(corner.X, corner.Y);
            var plane = new PlanarSurface3d(origin.Along(du, -corner.X).Along(dv, -corner.Y), du, dv);
            faces[i] = new(plane, net.ActiveSurfaceBounds, old.Loops.ToArray(), old.FirstSideIsReversed);
        }
        var sides = pair.Shells[0].Faces;
        var warning = new Brep(pair.Vertices.ToArray(), pair.Edges.ToArray(), pair.Loops.ToArray(), faces,
            [new(new(0), sides[..2].ToArray()), new(new(0), sides[2..].ToArray())], [new(true, [new(0), new(1)])]);
        var report = memo.Check(warning, out _);
        await Assert.That(report.IsValid).IsTrue();
        await Assert.That(report.Findings.Single().Kind).IsEqualTo(BrepValidationKind.SeparateFaceShells);
        await Assert.That(memo.Count).IsEqualTo(0);
        await Assert.That(() => memo.Check(Sheet(), out _, cancellationToken: new(true))).Throws<OperationCanceledException>();
        await Assert.That(memo.Count).IsEqualTo(0);
    }
}
