// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/surface_cvs/edit.rs::edit_faces (splice and report)
// and solidcore-record/src/brep/part.rs::part_uses.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class PortableRefitReportParityTests
{
    private static readonly BrepRefitContinuityLimits Keep = new(1e-3, Math.PI / 180, .01);

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_replay_faces_in_caller_order_and_keep_the_primary_radial_use_when_record_ids_are_permuted(bool swap)
    {
        var (input, seam, lower, upper) = Panels(swap);
        var snapshot = JsonSerializer.Serialize(input);
        var first = input.Edges[seam.Index].Uses!.Value[0];
        await Assert.That(first.Face).IsEqualTo(lower.Index);
        await Assert.That(first.TrimIndex).IsEqualTo(1);
        var before = BrepConverter.ToKernel(input, validateTopology: true);
        BrepFaceRefitPlan reduce = new(upper, 1, 1, 1, 1);
        BrepFaceRefitPlan retain = new(lower, 2, 1, 1, 1);
        BrepFaceRefitPlan[] order = [reduce, retain];
        var replay = BrepOperations.RefitSplineFaces(input, order, 3);
        var record = replay.Body ?? throw new InvalidOperationException("Missing portable body.");
        var report = replay.Report ?? throw new InvalidOperationException("Missing portable report.");
        await Assert.That(replay.Loss).IsNull();
        await Assert.That(report.Faces.Select(row => row.Face).SequenceEqual([upper, lower])).IsTrue();
        await Assert.That(report.Edges.Select(row => row.Edge.Index).SequenceEqual(Enumerable.Range(0, 7))).IsTrue();
        var inner = report.Edges.Single(row => row.Kind == BrepRefitEdgeKind.Inner);
        await Assert.That(inner.Edge).IsEqualTo(seam);
        await Assert.That(inner.MaximumMovement).IsEqualTo(replay.DeviationBounds[0]);
        await Assert.That(inner.AngleAfterDegrees ?? -1)
            .IsEqualTo(double.RadiansToDegrees(Math.Atan(.5) + Math.Atan(.25))).Within(1e-5);
        await Assert.That(replay.DeviationBounds[0]).IsGreaterThan(.25);
        await Assert.That(replay.DeviationBounds[1]).IsLessThan(1e-8);
        var after = BrepConverter.ToKernel(record, validateTopology: true);
        for (var i = 0; i < order.Length; i++)
        {
            var id = order[i].Face;
            var surface = after.GetFace(id).NurbsForm;
            var bound = before.GetFace(id).NurbsForm.GetCertifiedDeviationBound(surface);
            await Assert.That(surface.DegreeU).IsEqualTo(i + 1);
            await Assert.That(report.Faces[i].After.CountU).IsEqualTo(i + 2);
            await Assert.That(report.Faces[i].DeviationBound).IsEqualTo(bound);
            await Assert.That(replay.DeviationBounds[i]).IsEqualTo(bound);
        }
        await CheckUses(input, record);

        // The primary face of the join still supplies the lower patch. Reversing
        // the request list may only change the order of per-face diagnostics.
        var reversed = BrepOperations.RefitSplineFaces(input, [retain, reduce], 3);
        var again = reversed.Body ?? throw new InvalidOperationException("Missing reverse replay.");
        var rows = reversed.Report ?? throw new InvalidOperationException("Missing reverse report.");
        await Assert.That(rows.Faces.SequenceEqual(report.Faces.Reverse())).IsTrue();
        await Assert.That(rows.Edges.SequenceEqual(report.Edges)).IsTrue();
        await Assert.That(reversed.DeviationBounds.SequenceEqual(replay.DeviationBounds.Reverse())).IsTrue();
        await CheckUses(input, again);
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(snapshot);
    }

    [Test]
    public async Task Should_name_the_original_edge_on_a_grade_loss_and_prioritize_the_deviation_refusal()
    {
        var (input, seam, lower, upper) = Panels(true);
        var snapshot = JsonSerializer.Serialize(input);
        BrepFaceRefitPlan plan = new(upper, 1, 1, 1, 1);
        var accepted = BrepOperations.RefitSplineFaces(input, [plan], 3);
        var proposed = accepted.Body ?? throw new InvalidOperationException("Missing proposed chord.");
        var report = accepted.Report ?? throw new InvalidOperationException("Missing held seam.");
        var held = report.Edges.Single(edge => edge.Kind == BrepRefitEdgeKind.Held);
        await Assert.That(held.Edge).IsEqualTo(seam);
        await Assert.That(held.MaximumMovement).IsEqualTo(0d);
        await Assert.That(proposed.Edges[seam.Index].Uses!.Value[0].Face).IsEqualTo(lower.Index);
        await CheckUses(input, proposed);

        var guarded = BrepOperations.RefitSplineFaces(input, [plan], 3, Keep);
        var loss = guarded.Loss ?? throw new InvalidOperationException("Missing continuity refusal.");
        await Assert.That(guarded.Body).IsNull();
        await Assert.That(guarded.Report).IsNull();
        await Assert.That(loss.Edge).IsEqualTo(seam);
        await Assert.That(loss.Before).IsEqualTo(2);
        await Assert.That(loss.After).IsEqualTo((int?)0);
        await Assert.That(loss.AngleAfterDegrees).IsEqualTo(held.AngleAfterDegrees ?? -1).Within(1e-9);
        await Assert.That(guarded.DeviationBounds.SequenceEqual(accepted.DeviationBounds)).IsTrue();

        var miss = BrepOperations.RefitSplineFaces(input, [plan], .01, Keep);
        await Assert.That(miss.Body).IsNull();
        await Assert.That(miss.Report).IsNull();
        await Assert.That(miss.Loss).IsNull();
        await Assert.That(miss.DeviationBounds.SequenceEqual(accepted.DeviationBounds)).IsTrue();
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(snapshot);
    }

    [Test]
    public async Task Should_refuse_an_invalid_primary_occurrence_duplicates_and_cancellation_without_mutating_the_record()
    {
        var (input, seam, _, upper) = Panels(true);
        BrepFaceRefitPlan plan = new(upper, 1, 1, 1, 1);
        var edge = input.Edges[seam.Index];
        var uses = edge.Uses!.Value;
        var broken = input with { Edges = input.Edges.SetItem(seam.Index, edge with { Uses = [uses[1], uses[0]] }) };
        var snapshot = JsonSerializer.Serialize(input);
        await Assert.That(() => BrepOperations.RefitSplineFaces(broken, [plan], 3)).Throws<ArgumentException>();
        await Assert.That(() => BrepOperations.RefitSplineFaces(input, [plan, plan], 3)).Throws<ArgumentException>();
        await Assert.That(() => BrepOperations.RefitSplineFaces(input, [plan], 3, Keep, new(true)))
            .Throws<OperationCanceledException>();
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(snapshot);
    }

    private static async Task CheckUses(BrepRecord input, BrepRecord output)
    {
        await Assert.That(output.Faces.Length).IsEqualTo(input.Faces.Length);
        await Assert.That(output.Edges.Length).IsEqualTo(input.Edges.Length);
        await Assert.That(output.Vertices.SequenceEqual(input.Vertices)).IsTrue();
        await Assert.That(output.Shells.Single().Faces.SequenceEqual(input.Shells.Single().Faces)).IsTrue();
        for (var i = 0; i < input.Faces.Length; i++)
            await Assert.That(output.Faces[i].Loops.SequenceEqual(input.Faces[i].Loops)).IsTrue();
        for (var i = 0; i < input.Edges.Length; i++)
        {
            var a = input.Edges[i];
            var b = output.Edges[i];
            await Assert.That((b.StartVertex, b.EndVertex)).IsEqualTo((a.StartVertex, a.EndVertex));
            await Assert.That(b.Uses!.Value.SequenceEqual(a.Uses!.Value)).IsTrue();
        }
    }

    private static (BrepRecord Source, BrepEdgeId Seam, BrepFaceId Lower, BrepFaceId Upper) Panels(bool swap)
    {
        var patch = new BSplineSurface(2, 1, [new(0, 0, 0), new(0, 1, 0), new(1, 0, 1), new(1, 1, 1),
            new(2, 0, 0), new(2, 1, 0)], [0, 0, 0, 1, 1, 1], [0, 0, 1, 1]);
        var input = BrepConverter.ToRecordWithRadialUses(BrepPrimitives.CreateSplineSheetGrid(patch, [.25], []));
        var seam = Enumerable.Range(0, input.Edges.Length).Single(i => input.Edges[i].Uses is { Length: 2 });
        if (!swap)
            return (input, new(seam), new(0), new(1));

        // Keep the shell walk, reverse face and edge tables independently of
        // it. The first radial use now has the larger face ID. Both trim
        // positions and the order of the occurrences remain as authored.
        int Edge(int id) => input.Edges.Length - 1 - id;
        var mapped = input with
        {
            Faces = [input.Faces[1], input.Faces[0]],
            Shells = [.. input.Shells.Select(shell => shell with
            {
                Faces = [.. shell.Faces.Select(use => use with { Face = 1 - use.Face })],
            })],
            Loops = [.. input.Loops.Select(loop => loop with
            {
                Trims = [.. loop.Trims.Select(trim => trim with { Edge = trim.Edge is { } id ? Edge(id) : null })],
            })],
            Edges = [.. input.Edges.Reverse().Select(edge => edge with
            {
                Uses = [.. edge.Uses!.Value.Select(use => use with { Face = 1 - use.Face })],
            })],
        };
        mapped.ValidateStructure();
        return (mapped, new(Edge(seam)), new(1), new(0));
    }
}
