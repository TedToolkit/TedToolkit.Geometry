// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts current_call and nested profiled/unwind examples from solidcore-ops/src/session.rs.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class BrepOperationSessionTests
{
    [Test]
    public async Task Should_collect_real_calls_in_order_and_keep_the_kernel_scope_inside_each_call()
    {
        var box = BrepConverter.ToRecord(BrepPrimitives.CreateBox(default, 2, 3, 4));
        var rail = new LineSegment3d(default, new(2, 0, 0)).ToBSplineCurve();
        var outer = BrepOperationSession.Profile(() =>
        {
            var measured = BrepOperations.Measure(box);
            var nested = BrepOperationSession.Profile(() => BrepOperationSession.Run("linear_sweep", context =>
            {
                if (BrepOperationSession.CurrentCall != "linear_sweep")
                    throw new InvalidOperationException("Active call missing.");
                return BrepPrimitives.CreateLinearSweep(context, [rail], new(0, 0, 1), 3, capEnds: false);
            }));
            var boolean = BrepOperations.Boolean(box, box, BrepBooleanOperation.Intersection);
            return (measured, nested, boolean);
        });
        await Assert.That(outer.Value.measured.Volume).IsEqualTo(24d).Within(1e-8);
        await Assert.That(outer.Value.nested.Value.GetSurfaceArea()).IsEqualTo(6d).Within(1e-8);
        await Assert.That(outer.Value.boolean.Faces.Length).IsEqualTo(6);
        await Assert.That(outer.Calls.Select(c => c.Call).SequenceEqual(["measure", "linear_sweep", "boolean"])).IsTrue();
        await Assert.That(outer.Value.nested.Calls.Single()).IsEqualTo(outer.Calls[1]);
        var tree = outer.Calls[1].Profile.Scopes;
        await Assert.That(tree.Select(s => s.Name).SequenceEqual(["linear_sweep", "sweep::linear"])).IsTrue();
        await Assert.That(tree[1].Parent).IsEqualTo(tree[0].Id);
        await Assert.That(BrepOperationSession.CurrentCall).IsNull();
    }

    [Test]
    public async Task Should_restore_the_enclosing_collection_after_a_failed_or_cancelled_call()
    {
        var box = BrepConverter.ToRecord(BrepPrimitives.CreateBox(default, 1, 1, 1));
        using var cancelled = new CancellationTokenSource();
        cancelled.Cancel();
        var outer = BrepOperationSession.Profile(() =>
        {
            try
            {
                BrepOperationSession.Profile(() => BrepOperations.Boolean(box, box, BrepBooleanOperation.Union,
                    cancellationToken: cancelled.Token));
                throw new InvalidOperationException("Cancellation was ignored.");
            }
            catch (OperationCanceledException) { }
            try
            {
                BrepOperationSession.Run<int>("cancel_during", _ =>
                {
                    cancelled.Token.ThrowIfCancellationRequested();
                    return 1;
                });
                throw new InvalidOperationException("The started call ignored cancellation.");
            }
            catch (OperationCanceledException) { }
            try
            {
                BrepOperationSession.Run("outer", _ => BrepOperations.Measure(box));
                throw new ArithmeticException("Reentry was accepted.");
            }
            catch (InvalidOperationException) { }
            return BrepOperations.Measure(box);
        });
        await Assert.That(outer.Calls.Select(c => c.Call).SequenceEqual(["cancel_during", "outer", "measure"])).IsTrue();
        await Assert.That(outer.Value.Volume).IsEqualTo(1d).Within(1e-8);
        await Assert.That(BrepOperationSession.CurrentCall).IsNull();
    }

    [Test]
    public async Task Should_isolate_concurrent_calls_and_fresh_context_settings()
    {
        var other = new TaskCompletionSource<string?>(TaskCreationOptions.RunContinuationsAsynchronously);
        var outer = BrepOperationSession.Profile(() => BrepOperationSession.Run("first", first =>
        {
            first.DoingBoolean = true;
            var worker = new Thread(() =>
            {
                try
                {
                    var profiled = BrepOperationSession.Profile(() => BrepOperationSession.Run("second", second =>
                        (BrepOperationSession.CurrentCall, second.DoingBoolean)));
                    if (profiled.Value.DoingBoolean || profiled.Calls.Single().Call != "second")
                        throw new InvalidOperationException("Worker state leaked.");
                    other.SetResult(profiled.Value.CurrentCall);
                }
                catch (Exception ex) { other.SetException(ex); }
            });
            worker.Start();
            worker.Join();
            return BrepOperationSession.CurrentCall;
        }));
        await Assert.That(await other.Task).IsEqualTo("second");
        await Assert.That(outer.Value).IsEqualTo("first");
        await Assert.That(outer.Calls.Single().Call).IsEqualTo("first");
        await Assert.That(BrepOperationSession.Run("fresh", c => c.DoingBoolean)).IsFalse();
    }
}
