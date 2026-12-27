// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Exercises solidcore-ops/src/surface_cvs/edit.rs::follows and unproved
// with a curved neighbor, distinct parameter domains and unchanged spatial endpoints.

namespace TedToolkit.Geometry.Tests;

internal sealed class CurvedRefitFollowerParityTests
{
    private const double Tolerance = 1e-6;
    private static readonly double[] Cubic = [0, 0, 0, 0, 1, 1, 1, 1];
    private static readonly BrepFaceRefitPlan Plan = new(new(0), 2, 1, 1, 1);

    [Test]
    public async Task Should_recover_the_new_parabolic_trim_in_the_neighbors_own_clock_and_keep_its_support()
    {
        var (source, seam) = Panels(0);
        var use = source.GetRadialEdgeUses(seam).ToArray().Single(u => u.Face != Plan.Face);
        var neighbor = source.GetFace(use.Face);
        var loop = neighbor.Loops[use.LoopIndex];
        var oldTrim = source.GetLoop(loop).GetTrim(use.TrimIndex);
        var oldEdge = source.GetEdge(seam);
        await Assert.That(source.CheckTopology().Length).IsEqualTo(0);
        await Assert.That(source.TryBoundEdgeTrimGap(seam, Tolerance, out _)).IsTrue();
        await Assert.That(oldEdge.Curve.Evaluate(.25).Y).IsEqualTo(.16875).Within(1e-12);

        var edit = source.RefitSplineFacesWithReport([Plan], 1);
        var after = edit.Body ?? throw new InvalidOperationException("Missing refitted panel.");
        var report = edit.Report ?? throw new InvalidOperationException("Missing follower report.");
        var followed = report.Edges.Single(item => item.Edge == seam);
        await Assert.That(followed.Kind).IsEqualTo(BrepRefitEdgeKind.Followed);
        await Assert.That(followed.MaximumMovement).IsEqualTo(edit.DeviationBounds.Single());
        await Assert.That(followed.MaximumMovement).IsGreaterThan(.16);
        await Assert.That(after.GetFace(use.Face)).IsSameReferenceAs(neighbor);
        await Assert.That(after.GetRadialEdgeUses(seam).SequenceEqual(source.GetRadialEdgeUses(seam))).IsTrue();
        var trim = after.GetLoop(loop).GetTrim(use.TrimIndex);
        await Assert.That(trim.IsReversed).IsEqualTo(oldTrim.IsReversed);
        await Assert.That(ReferenceEquals(trim.ParameterCurve, oldTrim.ParameterCurve)).IsFalse();
        await Assert.That(after.CheckTopology().Length).IsEqualTo(0);
        await Assert.That(after.TryBoundEdgeTrimGap(seam, Tolerance, out var gap) && gap <= Tolerance).IsTrue();

        // The seam drops from a cubic to its symmetric quadratic least-squares
        // projection. The X and Z components already lie in that space.
        var edge = after.GetEdge(seam);
        foreach (var t in new[] { 0d, .125, .25, .5, .75, 1d })
        {
            var point = edge.Curve.Evaluate(t);
            var uv = trim.ParameterCurve.Evaluate(t);
            await Assert.That(point.X).IsEqualTo(3 * t).Within(1e-9);
            await Assert.That(point.Y).IsEqualTo(0d).Within(1e-9);
            await Assert.That(point.Z).IsEqualTo(3 * t * (1 - t)).Within(1e-9);
            await Assert.That(uv.X).IsEqualTo(-2 + 6 * t).Within(Tolerance);
            await Assert.That(uv.Y).IsEqualTo(0d).Within(Tolerance);
            await Assert.That(neighbor.NurbsForm.Evaluate(uv.X, uv.Y).OffsetFrom(point).Length)
                .IsLessThanOrEqualTo(Tolerance);
        }
    }

    [Test]
    public async Task Should_refuse_the_same_chord_when_only_its_ends_and_midpoint_still_lie_on_the_neighbor()
    {
        var (source, seam) = Panels(1);
        var neighbor = source.GetFace(new(1)).NurbsForm;
        await Assert.That(source.CheckTopology().Length).IsEqualTo(0);
        await Assert.That(source.TryBoundEdgeTrimGap(seam, Tolerance, out _)).IsTrue();
        // Matching X and Y fixes the UV pair uniquely. At t=.25 the new
        // Z would miss this support by .16875 even though t=0,.5,1 match.
        await Assert.That(neighbor.Evaluate(-.5, 0).Z).IsEqualTo(.5625 - .16875).Within(1e-12);
        await Assert.That(() => source.RefitSplineFaces([Plan], 1)).Throws<NotSupportedException>();
        await Assert.That(() => source.RefitSplineFacesWithReport([Plan], 1e-10)).Throws<NotSupportedException>();
        await Assert.That(source.GetEdge(seam).Curve.Evaluate(.25).Y).IsEqualTo(.16875).Within(1e-12);
    }

    private static (Brep Body, BrepEdgeId Seam) Panels(double tilt)
    {
        // The selected panel has a cubic boundary C(t)=(3t,y(t),3t(1-t)).
        // The high panel retains the entire support
        // S(6t-2,v)=(3t,v,3t(1-t)+tilt*(v-y(t))) with a curved bottom trim.
        double[] y = [0, .6, -.6, 0];
        double[] z = [0, 1, 1, 0];
        var points = new Point3d[8];
        var neighbor = new Point3d[8];
        var clock = new Point3d[4];
        for (var i = 0; i < 4; i++)
        {
            points[2 * i] = new(i, y[i] - 1, z[i]);
            points[2 * i + 1] = new(i, y[i], z[i]);
            neighbor[2 * i] = new(i, -1, z[i] + tilt * (-1 - y[i]));
            neighbor[2 * i + 1] = new(i, 2, z[i] + tilt * (2 - y[i]));
            clock[i] = new(2 * i - 2, y[i], 0);
        }
        var selected = new BSplineSurface(3, 1, points, Cubic, [0, 0, 1, 1]);
        var support = new BSplineSurface(3, 1, neighbor, [-2, -2, -2, -2, 4, 4, 4, 4], [-1, -1, 2, 2]);
        var low = BrepPrimitives.CreateSurfaceSheet(selected, tolerance: Tolerance);

        // Author the old UV spline explicitly to avoid invoking the projection
        // being tested while building the fixture. Each spatial edge and trim
        // uses its own common intrinsic interval, independent of loop traversal.
        var box = BrepPrimitives.CreateSurfaceSheet(support, new(-2, 0, 4, 2), Tolerance);
        var trims = box.GetLoop(new(0)).Edges.ToArray().Select(use => new BrepTrim(use)).ToArray();
        var edges = box.Edges.ToArray();
        var bottom = trims[0].Edge!.Value;
        edges[bottom.Index] = edges[bottom.Index] with { Curve = selected.CreateIsoCurveAtV(1), Interval = new(0, 1) };
        trims[0] = trims[0] with { ParameterCurve = new BSplineCurve(3, clock, Cubic) };
        var high = new Brep(box.Vertices.ToArray(), edges, [new(trims)], [new(support, [new(0)])],
            box.Shells.ToArray(), box.Regions.ToArray(), Tolerance);
        var joined = BrepStitcher.IntoShell([low, high], Tolerance).Body;
        var seam = joined.GetFaceEdgeIds(Plan.Face).Single(id => joined.GetRadialEdgeUses(id).Length == 2);
        return (joined, seam);
    }
}
