// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/tests/measure.rs::face_internal_points_lie_inside_each_face_and_honour_cancel.

using System.Collections;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class FaceInteriorPointsTests
{
    /// <summary>Matches single-face queries in caller order and preserves repeated and empty selections.</summary>
    [Test]
    public async Task Should_return_strict_interior_points_in_the_requested_order()
    {
        var body = CreateBox();
        var record = BrepConverter.ToRecord(body);
        var snapshot = BrepConverter.ToKernel(record, validateTopology: true);
        BrepFaceId[] faces = [new(4), new(1), new(5), new(0), new(2), new(3), new(4)];

        var batch = BrepOperations.GetFaceInteriorPoints(record, faces);
        await Assert.That(batch.Length).IsEqualTo(faces.Length);
        await Assert.That(BrepOperations.GetFaceInteriorPoints(record, Array.Empty<BrepFaceId>())).IsEmpty();
        for (var i = 0; i < faces.Length; i++)
        {
            var face = faces[i];
            var located = BrepOperations.TryGetFaceInteriorPoint(record, face, out var single);
            await Assert.That(located).IsTrue();
            await Assert.That(batch[i]).IsEqualTo(single);
            await Assert.That(snapshot.TryGetFaceInteriorPoint(face, out var legacy)).IsTrue();
            await Assert.That(single).IsEqualTo(legacy);
            var location = snapshot.ClassifyFaceUv(face, single.SurfaceParameters, 1e-9).Location;
            await Assert.That(location).IsEqualTo(BrepFacePointLocation.Interior);
        }
        await Assert.That(batch.Take(6).Select(sample => sample.Point).Distinct().Count()).IsEqualTo(6);
    }

    /// <summary>Reports an invalid face ID distinctly from a missing sample or cancellation.</summary>
    [Test]
    [Arguments(6)]
    [Arguments(int.MaxValue)]
    public async Task Should_refuse_out_of_range_face_ids(int index)
    {
        var record = BrepConverter.ToRecord(CreateBox());
        var invalid = new BrepFaceId(index);
        Action single = () => BrepOperations.TryGetFaceInteriorPoint(record, invalid, out _);
        Action batch = () => BrepOperations.GetFaceInteriorPoints(record, new BrepFaceId[] { new(0), invalid });

        await Assert.That(single).Throws<ArgumentOutOfRangeException>();
        await Assert.That(batch).Throws<ArgumentOutOfRangeException>();
    }

    /// <summary>Refuses face queries whose cancellation token is already canceled, including an empty batch.</summary>
    [Test]
    public async Task Should_cancel_single_and_batch_queries_at_entry()
    {
        var body = CreateBox();
        var record = BrepConverter.ToRecord(body);
        var token = new CancellationToken(canceled: true);
        Action kernel = () => body.TryGetFaceInteriorPoint(new(0), out _, token);
        Action single = () => BrepOperations.TryGetFaceInteriorPoint(record, new(0), out _, token);
        Action batch = () => BrepOperations.GetFaceInteriorPoints(record, new BrepFaceId[] { new(0) }, token);
        Action empty = () => BrepOperations.GetFaceInteriorPoints(record, Array.Empty<BrepFaceId>(), token);

        await Assert.That(kernel).Throws<OperationCanceledException>();
        await Assert.That(single).Throws<OperationCanceledException>();
        await Assert.That(batch).Throws<OperationCanceledException>();
        await Assert.That(empty).Throws<OperationCanceledException>();
    }

    /// <summary>Withholds the array when the caller cancels while the ordered batch is in progress.</summary>
    [Test]
    public async Task Should_cancel_in_progress_without_publishing_partial_results()
    {
        var record = BrepConverter.ToRecord(CreateBox());
        using var source = new CancellationTokenSource();
        var order = new CancelOnSecondFace(source);
        BrepFacePoint[]? published = null;
        Action run = () => published = BrepOperations.GetFaceInteriorPoints(record, order, source.Token);

        await Assert.That(run).Throws<OperationCanceledException>();
        await Assert.That(order.Lookups).IsEqualTo(2);
        await Assert.That(published).IsNull();
        await Assert.That(BrepOperations.GetFaceInteriorPoints(record, new BrepFaceId[] { new(0), new(1), new(2) }).Length)
            .IsEqualTo(3);
    }

    private static Brep CreateBox() =>
        BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(1, -2, 3)), 10, 20, 30);

    private sealed class CancelOnSecondFace(CancellationTokenSource source) : IReadOnlyList<BrepFaceId>
    {
        internal int Lookups { get; private set; }

        public int Count => 3;

        public BrepFaceId this[int index]
        {
            get
            {
                Lookups++;
                if (index == 1)
                    source.Cancel();
                return new(index);
            }
        }

        public IEnumerator<BrepFaceId> GetEnumerator() => Enumerable.Range(0, Count).Select(index => this[index]).GetEnumerator();

        IEnumerator IEnumerable.GetEnumerator() => GetEnumerator();
    }
}
