// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Exercises solidcore-ops/src/surface_cvs/edit.rs::edit_faces, the several-use side branch.

namespace TedToolkit.Geometry.Tests;

internal sealed class SplitBoundaryRefitParityTests
{
    private static readonly BrepRefitContinuityLimits Keep = new(1e-5, Math.PI / 180, .01);

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_hold_a_split_free_side_including_its_authored_clock_in_either_direction(bool reversed)
    {
        var (source, first, second) = Sheet(reversed);
        await Assert.That(source.CheckTopology().Length).IsEqualTo(0);
        var plan = new BrepFaceRefitPlan(new(0), 1, 3, 1, 2);
        var trial = source.RefitSplineFaces([plan], 1e-6);
        await Assert.That(trial.Body).IsNull();
        await Assert.That(trial.DeviationBounds.Single()).IsGreaterThan(.4);

        var result = source.RefitSplineFacesWithContinuity([plan], 3, Keep);
        var body = result.Body ?? throw new InvalidOperationException("Missing held fit.");
        await Assert.That(result.Loss).IsNull();
        await Assert.That(result.DeviationBounds.Single()).IsEqualTo(trial.DeviationBounds.Single());
        await Assert.That(body.GetFace(plan.Face).NurbsForm.DegreeU).IsEqualTo(1);
        await CheckHeld(source, body, first, second, reversed, 1);
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_keep_both_parts_on_an_unselected_neighbor_and_check_continuity_on_the_held_segments(bool reversed)
    {
        var (source, first, second) = Sheet(reversed, adjacent: true);
        await Assert.That(source.CheckTopology().Length).IsEqualTo(0);
        var other = new BrepFaceId(reversed ? 0 : 1);
        var plan = new BrepFaceRefitPlan(new(reversed ? 1 : 0), 1, 3, 1, 2);
        var result = source.RefitSplineFaces([plan], 3);
        var fitted = result.Body ?? throw new InvalidOperationException("Missing single-face refit.");
        await Assert.That(fitted.GetFace(other)).IsSameReferenceAs(source.GetFace(other));
        await CheckHeld(source, fitted, first, second, reversed, 2);

        // Across U the two patches come from x=2u, z=2u(1-u). The old
        // tangent is horizontal at .5. Either new chord has slope +/- .5.
        var guarded = source.RefitSplineFacesWithContinuity([plan], 3, Keep);
        var loss = guarded.Loss ?? throw new InvalidOperationException("Missing split-edge continuity loss.");
        await Assert.That(guarded.Body).IsNull();
        await Assert.That(loss.Edge).IsEqualTo(first);
        await Assert.That(loss.Before).IsEqualTo(2);
        await Assert.That(loss.After).IsEqualTo((int?)0);
        await Assert.That(loss.AngleAfterDegrees).IsEqualTo(double.RadiansToDegrees(Math.Atan(.5))).Within(1e-5);
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_refuse_a_split_side_that_cannot_hold_its_complete_row_before_the_fit(bool adjacent)
    {
        var (source, first, _) = Sheet(true, adjacent);
        var face = new BrepFaceId(adjacent ? 1 : 0);
        var plan = new BrepFaceRefitPlan(face, 1, 2, 1, 2);
        // Even a free edge split into two pieces needs the original cubic
        // row. A planar follower or a generous deviation limit cannot free it.
        await Assert.That(() => source.RefitSplineFaces([plan], 100)).Throws<NotSupportedException>()
            .WithMessageMatching("*split*");
        await Assert.That(() => source.RefitSplineFacesWithContinuity([plan], 1e-9, Keep)).Throws<NotSupportedException>()
            .WithMessageMatching("*split*");
        await Assert.That(source.GetRadialEdgeUses(first).Length).IsEqualTo(adjacent ? 2 : 1);
    }

    [Test]
    public async Task Should_refuse_a_split_join_between_two_requested_faces_or_between_two_uses_of_the_same_face()
    {
        var (pair, _, _) = Sheet(false, adjacent: true);
        BrepFaceRefitPlan[] both = [new(new(1), 1, 3, 1, 2), new(new(0), 1, 3, 1, 2)];
        await Assert.That(() => pair.RefitSplineFaces(both, 3)).Throws<NotSupportedException>()
            .WithMessageMatching("*split*");

        var (closed, first, second) = Sheet(true, closed: true);
        await Assert.That(closed.CheckTopology().Length).IsEqualTo(0);
        foreach (var edge in new[] { first, second })
            await Assert.That(closed.GetRadialEdgeUses(edge).ToArray().Select(use => use.Face.Index).SequenceEqual([0, 0])).IsTrue();
        BrepFaceRefitPlan plan = new(new(0), 3, 3, 1, 2);
        await Assert.That(() => closed.RefitSplineFacesWithContinuity([plan], 3, Keep)).Throws<NotSupportedException>()
            .WithMessageMatching("*split*");
    }

    private static async Task CheckHeld(Brep before, Brep after, BrepEdgeId first, BrepEdgeId second,
        bool reversed, int uses)
    {
        await Assert.That(after.CheckTopology().Length).IsEqualTo(0);
        await Assert.That(after.Edges.Length).IsEqualTo(before.Edges.Length);
        await Assert.That(after.Vertices.Length).IsEqualTo(before.Vertices.Length);
        var face = new BrepFaceId(uses == 2 && reversed ? 1 : 0);
        var loop = after.GetLoop(after.GetFace(face).Loops[0]);
        await Assert.That(loop.TrimCount).IsEqualTo(5);
        var start = reversed ? 3 : 1;
        await Assert.That(loop.GetTrim(start).Edge).IsEqualTo((BrepEdgeId?)(reversed ? second : first));
        await Assert.That(loop.GetTrim(start + 1).Edge).IsEqualTo((BrepEdgeId?)(reversed ? first : second));
        await Assert.That(loop.GetTrim(start).IsReversed).IsEqualTo(reversed);

        // A uniform re-fit would use .5. The held slot keeps its exact authored value.
        var fit = after.GetFace(face).NurbsForm;
        await Assert.That(fit.KnotsV[4]).IsEqualTo(double.BitIncrement(.5));
        foreach (var id in new[] { first, second })
        {
            var original = before.GetEdge(id);
            var current = after.GetEdge(id);
            await Assert.That(current).IsEqualTo(original);
            await Assert.That(current.Curve).IsSameReferenceAs(original.Curve);
            await Assert.That(after.TryBoundEdgeTrimGap(id, after.Tolerance, out _)).IsTrue();
            var radial = before.GetRadialEdgeUses(id).ToArray();
            await Assert.That(radial.Length).IsEqualTo(uses);
            await Assert.That(after.GetRadialEdgeUses(id).SequenceEqual(radial)).IsTrue();
            foreach (var use in radial)
            {
                var prior = before.GetLoop(before.GetFace(use.Face).Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
                var kept = after.GetLoop(after.GetFace(use.Face).Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
                await Assert.That(kept.IsReversed).IsEqualTo(prior.IsReversed);
                await Assert.That(kept.ParameterCurve).IsSameReferenceAs(prior.ParameterCurve);
            }
        }
    }

    private static (Brep Body, BrepEdgeId First, BrepEdgeId Second) Sheet(bool reversed, bool adjacent = false,
        bool closed = false)
    {
        var points = new Point3d[closed ? 20 : 15];
        for (var i = 0; i < points.Length; i++)
        {
            var row = i / 5;
            var x = closed ? row switch { 1 => 1, 2 => -1, _ => 0 } : row;
            points[i] = new(x, i % 5, row == 1 || closed && row == 2 ? 1 : 0);
        }
        double[] u = closed ? [0, 0, 0, 0, 1, 1, 1, 1] : [0, 0, 0, 1, 1, 1];
        var patch = new BSplineSurface(closed ? 3 : 2, 3, points, u, [0, 0, 0, 0, double.BitIncrement(.5), 1, 1, 1, 1]);
        var grid = BrepPrimitives.CreateSplineSheetGrid(patch, adjacent ? [.5] : [], []);
        var edge = grid.GetLoop(new(0)).Edges[reversed && !adjacent ? 3 : 1].Edge;
        return Split(grid, edge);
    }

    // Split the spatial interval once, retaining a single authored curve. Each use
    // has its own UV line, parameterized in the increasing intrinsic edge clock.
    private static (Brep Body, BrepEdgeId First, BrepEdgeId Second) Split(Brep sheet, BrepEdgeId id)
    {
        const double at = .625;
        var original = sheet.GetEdge(id);
        var middle = new BrepVertexId(sheet.Vertices.Length);
        var next = new BrepEdgeId(sheet.Edges.Length);
        BrepEdge[] edges = [.. sheet.Edges, original with { Interval = new(at, 1), StartVertex = middle }];
        edges[id.Index] = original with { Interval = new(0, at), EndVertex = middle };
        var loops = sheet.Loops.ToArray();
        for (var i = 0; i < loops.Length; i++)
        {
            var trims = new List<BrepTrim>();
            foreach (var use in loops[i].Edges)
            {
                var trim = new BrepTrim(use);
                if (use.Edge != id)
                {
                    trims.Add(trim);
                    continue;
                }
                var (a, b) = ((BSplineCurve)use.ParameterCurve).Split(at);
                var first = trim with { ParameterCurve = a };
                var second = trim with { Edge = next, ParameterCurve = b };
                trims.Add(use.IsReversed ? second : first);
                trims.Add(use.IsReversed ? first : second);
            }
            loops[i] = new(trims.ToArray());
        }
        BrepVertex[] vertices = [.. sheet.Vertices, new(original.Curve.Evaluate(at))];
        var body = new Brep(vertices, edges, loops, sheet.Faces.ToArray(), sheet.Shells.ToArray(),
            sheet.Regions.ToArray(), sheet.Tolerance);
        return (body, id, next);
    }
}
