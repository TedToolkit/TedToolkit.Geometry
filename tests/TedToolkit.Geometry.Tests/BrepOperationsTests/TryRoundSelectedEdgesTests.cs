// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class TryRoundSelectedEdgesTests
{
    /// <summary>Applies square-ended ordinary rounds and retains each guide's radius when the selection is reversed.</summary>
    [Test]
    [Arguments(1, false)]
    [Arguments(2, false)]
    [Arguments(2, true)]
    public async Task Should_use_the_ordinary_box_construction(int count, bool reverse)
    {
        const double frontRadius = 2;
        const double rearRadius = 1.5;
        var box = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(0, -5, 0)), 10, 10, 10);
        var source = BrepConverter.ToRecord(box);
        var prior = JsonSerializer.Serialize(source);
        var front = Pick(box, new(5, -5, 10));
        var rear = Pick(box, new(5, 5, 10));
        BrepEdgeRound[] rounds = count == 1 ? [new(front, frontRadius)] :
            reverse ? [new(rear, rearRadius), new(front, frontRadius)] : [new(front, frontRadius), new(rear, rearRadius)];
        await Assert.That(box.TryPlanBlendRunOut(rounds.Select(round => round.Edge).ToArray(), BrepBlendRunOutKind.Round,
            rounds.Select(round => round.Radius).ToArray(), out _)).IsFalse();

        var success = BrepOperations.TryRoundSelectedEdges(source, rounds, out var record, out var faces);

        await Assert.That(success).IsTrue();
        await Assert.That(record).IsNotNull();
        await Assert.That(faces.Length).IsEqualTo(count);
        await Assert.That(faces.SequenceEqual(faces.OrderBy(face => face.Index))).IsTrue();
        record!.ValidateTopology(requireMatchingTrimParameters: true);
        var result = BrepConverter.ToKernel(record!, validateTopology: true);
        await Assert.That(result.IsManifoldSolid).IsTrue();
        await Assert.That(result.GetMaterialCensus()).IsEqualTo((1, 0));
        var removed = rounds.Sum(round => 10 * (1 - Math.PI / 4) * round.Radius * round.Radius);
        await Assert.That(box.GetVolume(1e-9) - result.GetVolume(1e-9)).IsEqualTo(removed).Within(1e-7);

        foreach (var round in rounds)
        {
            var sign = round.Edge == front ? -1 : 1;
            var witness = RoundWitness(5, sign, round.Radius);
            var matches = faces.Where(face => result.TryGetFaceParametersAtPoint(face, witness, 1e-8, out _)).ToArray();
            await Assert.That(matches.Length).IsEqualTo(1);
            var label = record!.Faces[matches[0].Index].SurfaceLabel as CylinderSurfaceRecord;
            await Assert.That(label).IsNotNull();
            await Assert.That(label!.Radius).IsEqualTo(round.Radius);
        }
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(prior);
    }

    /// <summary>Rounds the complete box at one radius and returns the 20 new faces in the same record order for either selection.</summary>
    [Test]
    public async Task Should_round_all_box_edges_in_either_selection_order()
    {
        const double length = 30;
        const double width = 20;
        const double height = 10;
        const double radius = 2;
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, length, width, height);
        var source = BrepConverter.ToRecord(box);
        var prior = JsonSerializer.Serialize(source);
        var rounds = Enumerable.Range(0, source.Edges.Length).Select(index => new BrepEdgeRound(new(index), radius)).ToArray();

        var forward = BrepOperations.TryRoundSelectedEdges(source, rounds, out var record, out var faces);
        var reverse = BrepOperations.TryRoundSelectedEdges(source, rounds.Reverse().ToArray(), out var reversed, out var reversedFaces);

        await Assert.That(forward && reverse).IsTrue();
        await Assert.That(record).IsNotNull();
        await Assert.That(reversed).IsNotNull();
        await Assert.That(JsonSerializer.Serialize(reversed)).IsEqualTo(JsonSerializer.Serialize(record));
        await Assert.That(reversedFaces.SequenceEqual(faces)).IsTrue();
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(prior);

        var output = record!;
        output.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(output.Edges.All(edge => edge.Uses is { } uses && uses.Length == 2)).IsTrue();
        var result = BrepConverter.ToKernel(output, validateTopology: true);
        await Assert.That(result.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(result.IsManifoldSolid).IsTrue();
        await Assert.That(result.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((result.Faces.Length, result.Edges.Length, result.Vertices.Length)).IsEqualTo((26, 48, 24));
        var made = Enumerable.Range(0, output.Faces.Length)
            .Where(index => output.Faces[index].SurfaceLabel is CylinderSurfaceRecord or BallPatchSurfaceRecord)
            .Select(index => new BrepFaceId(index));
        await Assert.That(faces.Length).IsEqualTo(20);
        await Assert.That(faces.SequenceEqual(made)).IsTrue();
        await Assert.That(faces.Count(id => output.Faces[id.Index].SurfaceLabel is CylinderSurfaceRecord { Radius: radius })).IsEqualTo(12);
        await Assert.That(faces.Count(id => output.Faces[id.Index].SurfaceLabel is BallPatchSurfaceRecord { Radius: radius })).IsEqualTo(8);

        // The closed-form rounded block in solidcore-ops/tests/blend.rs::a_block_s_rounds_between_planes_take_their_closed_forms.
        var straightLengths = 4 * (length + width + height - 6 * radius);
        var volume = length * width * height - (1 - Math.PI / 4) * radius * radius * straightLengths -
            8 * (1 - Math.PI / 6) * radius * radius * radius;
        await Assert.That(result.GetVolume(1e-9)).IsEqualTo(volume).Within(volume * 1e-9);
    }

    /// <summary>Distinguishes the supported eleven-edge mitred box from unequal or oversized whole-box rounds.</summary>
    [Test]
    [Arguments(11, 2d, 10d)]
    [Arguments(12, 1.5d, 10d)]
    [Arguments(12, 2d, 4d)]
    public async Task Should_refuse_an_unsupported_whole_box_selection(int count, double lastRadius, double height)
    {
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 30, 20, height);
        var source = BrepConverter.ToRecord(box);
        var prior = JsonSerializer.Serialize(source);
        var rounds = Enumerable.Range(0, count).Select(index => new BrepEdgeRound(new(index), index == count - 1 ? lastRadius : 2)).ToArray();

        var success = BrepOperations.TryRoundSelectedEdges(source, rounds, out var record, out var faces);

        if (count == 11)
        {
            // #22467 admits an eleven-edge selection: six ball corners and a mitre at each end of the omitted edge.
            await Assert.That(success).IsTrue();
            record!.ValidateTopology(requireMatchingTrimParameters: true);
            var result = BrepConverter.ToKernel(record, validateTopology: true);
            await Assert.That(result.CheckBrep(BrepValidationLevel.Full).IsValid && result.CheckOutwardSolid().IsOutward
                && result.IsManifoldSolid).IsTrue();
            await Assert.That((result.Faces.Length, result.Edges.Length, result.Vertices.Length)).IsEqualTo((23, 43, 22));
            await Assert.That(faces.Length).IsEqualTo(17);
            await Assert.That(faces.Distinct().Count()).IsEqualTo(17);
            await Assert.That(faces.Count(id => record.Faces[id.Index].SurfaceLabel is CylinderSurfaceRecord { Radius: 2 })).IsEqualTo(11);
            await Assert.That(faces.Count(id => record.Faces[id.Index].SurfaceLabel is BallPatchSurfaceRecord { Radius: 2 })).IsEqualTo(6);
            var omitted = box.GetEdge(new(11));
            var middle = omitted.Curve.Evaluate(omitted.Interval.Midpoint);
            await Assert.That(result.ClosestEdgeTo(middle)!.Value.Distance).IsLessThan(1e-8);
            await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(prior);
            return;
        }

        await Assert.That(success).IsFalse();
        await Assert.That(record).IsNull();
        await Assert.That(faces.IsEmpty).IsTrue();
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(prior);
    }

    /// <summary>Falls back on the original cylinder-ended bar and returns trimmed round faces in output record order.</summary>
    [Test]
    [Arguments(1, false, 16.714055107294)]
    [Arguments(2, false, 33.42811021458715)]
    [Arguments(2, true, 33.42811021458715)]
    public async Task Should_carry_rounds_through_the_curved_end(int count, bool reverse, double removedVolume)
    {
        const double radius = 2;
        var bar = CreateBar();
        var station = Math.Sqrt(375) / 2;
        var front = Pick(bar, new(station, -5, 10));
        var rear = Pick(bar, new(station, 5, 10));
        var source = BrepConverter.ToRecordWithRadialUses(bar);
        var prior = JsonSerializer.Serialize(source);
        BrepEdgeRound[] rounds = count == 1 ? [new(front, radius)] :
            reverse ? [new(rear, radius), new(front, radius)] : [new(front, radius), new(rear, radius)];
        await Assert.That(ExactRoundBuilder.TryRoundEdges(bar, rounds, out _)).IsFalse();

        var success = BrepOperations.TryRoundSelectedEdges(source, rounds, out var record, out var faces);

        await Assert.That(success).IsTrue();
        await Assert.That(record).IsNotNull();
        await Assert.That(faces.Length).IsEqualTo(count);
        await Assert.That(faces.SequenceEqual(faces.OrderBy(face => face.Index))).IsTrue();
        var result = BrepConverter.ToKernel(record!, validateTopology: true);
        await Assert.That(result.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(result.IsManifoldSolid).IsTrue();
        await Assert.That(result.GetMaterialCensus()).IsEqualTo((1, 0));
        await Assert.That((result.Faces.Length, result.Edges.Length, result.Vertices.Length)).IsEqualTo((6 + count, 12 + 3 * count, 8 + 2 * count));
        await Assert.That(bar.GetVolume(1e-7) - result.GetVolume(1e-7)).IsEqualTo(removedVolume).Within(count * 1e-5);

        var end = result.ClassifyPoint(new(20, 0, 5)).Boundary?.Face;
        await Assert.That(end.HasValue).IsTrue();
        var endEdges = result.GetFaceEdgeIds(end.GetValueOrDefault());
        var witnessed = new HashSet<BrepFaceId>();
        foreach (var round in rounds)
        {
            var sign = round.Edge == front ? -1 : 1;
            var witness = RoundWitness(station, sign, round.Radius);
            var matches = faces.Where(face => result.TryGetFaceParametersAtPoint(face, witness, 1e-8, out _)).ToArray();
            await Assert.That(matches.Length).IsEqualTo(1);
            await Assert.That(witnessed.Add(matches[0])).IsTrue();
            await Assert.That(result.GetFaceEdgeIds(matches[0]).Intersect(endEdges).Count()).IsEqualTo(1);
        }
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(prior);
    }

    /// <summary>Refuses repeated picks and overlapping box rounds without publishing any partial result.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_refuse_an_unusable_selection_atomically(bool repeated)
    {
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 2, 10);
        var source = BrepConverter.ToRecord(box);
        var first = new BrepEdgeRound(Pick(box, new(5, 0, 10)), repeated ? .5 : 1.5);
        var second = repeated ? first : new BrepEdgeRound(Pick(box, new(5, 2, 10)), 1.5);
        await Assert.That(BrepOperations.TryRoundBoxEdge(source, first.Edge, first.Radius, out _, out _)).IsTrue();

        var success = BrepOperations.TryRoundSelectedEdges(source, [first, second], out var record, out var faces);

        await Assert.That(success).IsFalse();
        await Assert.That(record).IsNull();
        await Assert.That(faces.IsEmpty).IsTrue();
    }

    /// <summary>Rejects an ordinary box whose authored UV trim traverses only part of the spatial edge.</summary>
    [Test]
    public async Task Should_reject_a_trim_interval_that_does_not_match_its_ordinary_edge()
    {
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 2, 10);
        var source = BrepConverter.ToRecord(box);
        var loop = source.Loops[0];
        var trim = loop.Trims[0] with { ParameterInterval = new(.1, .9) };
        var mismatched = source with { Loops = source.Loops.SetItem(0, loop with { Trims = loop.Trims.SetItem(0, trim) }) };
        BrepEdgeRound[] rounds = [new(Pick(box, new(5, 0, 10)), .5), new(Pick(box, new(5, 2, 10)), .5)];

        mismatched.ValidateTopology();
        await Assert.That(BrepOperations.TryRoundSelectedEdges(source, rounds, out _, out _)).IsTrue();
        await Assert.That(() => BrepOperations.TryRoundSelectedEdges(mismatched, rounds, out _, out _))
            .Throws<ArgumentException>();
    }

    /// <summary>Propagates cancellation before trying either construction.</summary>
    [Test]
    public async Task Should_propagate_cancellation()
    {
        var bar = CreateBar();
        var source = BrepConverter.ToRecordWithRadialUses(bar);
        var edge = Pick(bar, new(Math.Sqrt(375) / 2, -5, 10));
        var cancellationToken = new CancellationToken(canceled: true);

        await Assert.That(() => BrepOperations.TryRoundSelectedEdges(source, [new(edge, 2)], out _, out _, cancellationToken))
            .Throws<OperationCanceledException>();
    }

    private static Point3d RoundWitness(double station, int sign, double radius)
    {
        var inset = radius * (1 - 1 / Math.Sqrt(2));
        return new(station, sign * (5 - inset), 10 - inset);
    }

    private static Brep CreateBar()
    {
        // The cylindrical end and radius are from fork_4a58f3d_round_ending_on_a_cylinder.rs.
        var end = Math.Sqrt(375);
        var angle = Math.Asin(.25);
        var circle = new Circle3d(Frame3d.Identity, 20);
        return BrepPrimitives.CreateLinearSweep([
            Line(new(0, -5, 0), new(end, -5, 0)),
            new CircularArc3d(circle, -angle, angle).ToBSplineCurve(),
            Line(new(end, 5, 0), new(0, 5, 0)),
            Line(new(0, 5, 0), new(0, -5, 0)),
        ], new(0, 0, 1), 10);

        static BSplineCurve Line(Point3d start, Point3d finish) => new LineSegment3d(start, finish).ToBSplineCurve();
    }

    private static BrepEdgeId Pick(Brep body, Point3d point) => new(Enumerable.Range(0, body.Edges.Length).Single(index =>
    {
        var edge = body.GetEdge(new(index));
        return edge.Curve.Evaluate(edge.Interval.Midpoint).OffsetFrom(point).Length <= 1e-8;
    }));
}
