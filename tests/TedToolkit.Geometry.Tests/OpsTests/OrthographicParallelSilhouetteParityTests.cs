// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts serial_and_parallel_work_draw_the_same_bits and
// placements_sharing_a_body_and_turn_draw_as_unshared_ones in solidcore-hlr/src/hlr/tests.rs.

namespace TedToolkit.Geometry.Tests.OpsTests;

internal sealed class OrthographicParallelSilhouetteParityTests
{
    private static Brep Heads()
    {
        var sphere = BrepPrimitives.CreateSphere(Frame3d.Identity, 2);
        return BrepStitcher.Compose([sphere, sphere.Translate(new(7, 0, 0))]);
    }

    [Test]
    public async Task Should_schedule_the_two_supports_of_one_request_before_the_track_limit_is_reported()
    {
        // Neither sphere has a drawable edge. The silhouette limit stops this call before
        // projected crossings, ray tests or coverage can submit any other parallel phase.
        var body = Heads();
        var scheduler = new TraceScheduler();
        var options = new OrthographicSceneOptions { MaximumWorkers = 2, WorkerScheduler = scheduler, MaximumTracks = 0 };
        var error = await Assert.That(() => OrthographicScene.Project([body], [new(0)], Frame3d.Identity, options))
            .Throws<OrthographicSceneLimitException>();
        await Assert.That(error?.Limit).IsEqualTo(OrthographicSceneLimit.Tracks);
        await Assert.That(scheduler.Queued).IsGreaterThan(0);

        using var cancel = new CancellationTokenSource();
        var stopping = new TraceScheduler(cancel.Cancel);
        var cancelled = await Assert.That(() => OrthographicScene.Project([body], [new(0)], Frame3d.Identity,
            options with { WorkerScheduler = stopping }, cancel.Token)).Throws<OperationCanceledException>();
        await Assert.That(cancelled?.CancellationToken).IsEqualTo(cancel.Token);
    }

    [Test]
    public async Task Should_restore_support_order_and_charge_each_placement_sharing_one_trace()
    {
        var body = Heads();
        OrthographicPlacement[] repeated = [new(0), new(0, Frame3d.Identity.Translate(new(0, 9, 0)))];
        var serial = OrthographicScene.Project([body, body], [new(0), new(1, repeated[1].Frame)], Frame3d.Identity);
        await Assert.That(serial.Lines.Length).IsEqualTo(4);
        await Assert.That(serial.Lines.All(line => line.Source is OrthographicSceneSource.Silhouette)).IsTrue();
        foreach (var count in new[] { 1, 2, 4, 0 })
        {
            var settings = new OrthographicSceneOptions { MaximumWorkers = count, MaximumTracks = 4 };
            var drawing = OrthographicScene.Project([body], repeated, Frame3d.Identity, settings);
            await Assert.That(drawing.UnsupportedFaces.SequenceEqual(serial.UnsupportedFaces)).IsTrue();
            await Assert.That(drawing.Lines.Length).IsEqualTo(serial.Lines.Length);
            for (var i = 0; i < serial.Lines.Length; i++)
            {
                var expected = serial.Lines[i];
                var actual = drawing.Lines[i];
                await Assert.That(actual.Placement).IsEqualTo(i / 2);
                await Assert.That(actual.Source).IsEqualTo(expected.Source);
                var piece = actual.Pieces.Single();
                var baseline = expected.Pieces.Single();
                await Assert.That(piece.Interval).IsEqualTo(baseline.Interval);
                await Assert.That(piece.Visibility).IsEqualTo(baseline.Visibility);
                await Assert.That(piece.IsCovered).IsEqualTo(baseline.IsCovered);
                await Assert.That(piece.Geometry.SequenceEqual(baseline.Geometry)).IsTrue();
            }
            var error = await Assert.That(() => OrthographicScene.Project([body], repeated, Frame3d.Identity,
                settings with { MaximumTracks = 3 })).Throws<OrthographicSceneLimitException>();
            await Assert.That(error?.Limit).IsEqualTo(OrthographicSceneLimit.Tracks);
        }
    }

    private sealed class TraceScheduler(Action? onQueue = null) : TaskScheduler
    {
        private int _queued;
        internal int Queued => Volatile.Read(ref _queued);

        protected override void QueueTask(Task task)
        {
            if (Interlocked.Increment(ref _queued) == 1)
                onQueue?.Invoke();
            ThreadPool.QueueUserWorkItem(item => TryExecuteTask(item), task, preferLocal: false);
        }

        protected override bool TryExecuteTaskInline(Task task, bool taskWasPreviouslyQueued) => false;
        protected override IEnumerable<Task> GetScheduledTasks() => [];
    }
}
