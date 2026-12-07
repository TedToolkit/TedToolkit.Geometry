using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.OpsTests;

internal sealed class OrthographicWorkersTests
{
    private static readonly Frame3d View = Frame3d.TryCreate(default, new(1, 0, 0), new(0, -1, 0), out var frame)
        ? frame : throw new InvalidOperationException("The worker test frame is invalid.");

    [Test]
    public async Task Should_preserve_mixed_scene_order_geometry_and_coverage_on_workers()
    {
        var expected = (await Native())["projected-workers-mixed"];
        await Assert.That(expected.Skip(3).SequenceEqual([1d, 0d, 1d, 1d])).IsTrue();
        var definitions = new[] { BrepConverter.ToRecord(Panel()),
            BrepConverter.ToRecord(BrepPrimitives.CreateSphere(Frame3d.Identity, 2)) };
        OrthographicPlacementRecord[] placements = [At(0, 0), At(0, 0), At(1, 8)];
        var view = FrameConverter.ToRecord(View);
        var scheduler = new ObservedScheduler();
        var serial = OrthographicSceneOperations.Project(definitions, placements, view, new()
        {
            MaximumWorkers = 1,
            WorkerScheduler = scheduler,
        });
        await Assert.That(scheduler.Queued).IsEqualTo((int)expected[4]);
        await Assert.That(serial.Lines.Length).IsEqualTo((int)expected[0]);
        await Assert.That(serial.Lines.Count(line => line.Source is OrthographicSceneSource.Silhouette)).IsEqualTo((int)expected[1]);
        await Assert.That(serial.Lines.SelectMany(line => line.Pieces).Count(piece => piece.IsCovered)).IsEqualTo((int)expected[2]);
        var baseline = JsonSerializer.Serialize(serial);
        foreach (var count in new[] { 2, 4, 0 })
        {
            var before = scheduler.Queued;
            var drawing = OrthographicSceneOperations.Project(definitions, placements, view,
                new() { MaximumWorkers = count, WorkerScheduler = scheduler });
            if (count > 1)
                await Assert.That(scheduler.Queued).IsGreaterThan(before);
            await Assert.That(drawing.Lines.Select(line => line.Source).SequenceEqual(serial.Lines.Select(line => line.Source))).IsTrue();
            await Assert.That(JsonSerializer.Serialize(drawing)).IsEqualTo(baseline);
        }
    }

    [Test]
    public async Task Should_enforce_the_same_whole_scene_budgets_on_workers()
    {
        var expected = (await Native())["projected-workers-limits"];
        await Assert.That(expected.Skip(2).All(value => value == 1)).IsTrue();
        var tracks = (int)expected[0];
        var rays = (int)expected[1];
        var panel = Panel();
        var placements = Enumerable.Range(0, 4).Select(i => new OrthographicPlacement(0, FrameAt(8 * i))).ToArray();
        foreach (var count in new[] { 1, 4 })
        {
            var options = new OrthographicSceneOptions { MaximumWorkers = count, MaximumTracks = tracks, MaximumRays = rays };
            OrthographicSceneProjection Draw(OrthographicSceneOptions settings) =>
                OrthographicScene.Project([panel], placements, View, settings);

            await Assert.That(Draw(options).Lines.Length).IsEqualTo(tracks);
            var trackError = await Assert.That(() => Draw(options with { MaximumTracks = tracks - 1 }))
                .Throws<OrthographicSceneLimitException>();
            await Assert.That(trackError?.Limit).IsEqualTo(OrthographicSceneLimit.Tracks);
            await Assert.That(trackError?.Maximum).IsEqualTo(tracks - 1);
            var rayError = await Assert.That(() => Draw(options with { MaximumRays = rays - 1 }))
                .Throws<OrthographicSceneLimitException>();
            await Assert.That(rayError?.Limit).IsEqualTo(OrthographicSceneLimit.Rays);
            await Assert.That(rayError?.Maximum).IsEqualTo(rays - 1);
        }
    }

    [Test]
    public async Task Should_return_the_callers_cancellation_when_a_parallel_phase_starts()
    {
        var expected = (await Native())["projected-workers-mixed"];
        await Assert.That(expected[6]).IsEqualTo(1d);
        using var cancellation = new CancellationTokenSource();
        var scheduler = new ObservedScheduler(cancellation.Cancel);
        var panel = Panel();
        var error = await Assert.That(() => OrthographicScene.Project([panel, panel], [new(0), new(1)], View,
            new() { MaximumWorkers = 4, WorkerScheduler = scheduler }, cancellation.Token)).Throws<OperationCanceledException>();
        await Assert.That(scheduler.Queued).IsGreaterThan(0);
        await Assert.That(error?.CancellationToken).IsEqualTo(cancellation.Token);
        await Assert.That(() => OrthographicScene.Project([], [], View, new() { MaximumWorkers = -1 }))
            .Throws<ArgumentOutOfRangeException>();
    }

    private static Brep Panel() => BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 4, 2);

    private static OrthographicPlacementRecord At(int body, double x) => new(body, FrameConverter.ToRecord(FrameAt(x)));

    private static Frame3d FrameAt(double x) => Frame3d.Identity.Translate(new(x, 0, 0));

    private static Task<IReadOnlyDictionary<string, double[]>> Native() =>
        SolidCoreReference.ReadObservations("geometric_queries", "TEDTOOLKIT_GEOMETRIC_QUERIES_REFERENCE");

    private sealed class ObservedScheduler(Action? onFirstQueue = null) : TaskScheduler
    {
        private int _queued;

        internal int Queued => Volatile.Read(ref _queued);

        protected override void QueueTask(Task task)
        {
            if (Interlocked.Increment(ref _queued) == 1)
                onFirstQueue?.Invoke();
            ThreadPool.QueueUserWorkItem(item => TryExecuteTask(item), task, preferLocal: false);
        }

        protected override bool TryExecuteTaskInline(Task task, bool taskWasPreviouslyQueued) => false;

        protected override IEnumerable<Task> GetScheduledTasks() => [];
    }
}
