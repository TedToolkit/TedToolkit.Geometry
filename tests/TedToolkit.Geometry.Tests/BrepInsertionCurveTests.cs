// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the domain-collision and temporary-curve destruction tests in insertion/curves.rs.

namespace TedToolkit.Geometry.Tests;

internal sealed class BrepInsertionCurveTests
{
    [Test]
    public async Task Should_retain_an_exact_unclamped_discontinuous_rational_copy_in_its_issuing_store()
    {
        var context = new KernelGeometryContext();
        var first = new BrepInsertionCurves(context);
        var sameContext = new BrepInsertionCurves(context);
        var foreign = new BrepInsertionCurves(new());
        var source = BSplineCurve.FromControlNet(1, [new(-2,0,0), new(1,0,0), new(2,1,0), new(3,2,0)],
            [-1, 0, .5, .5, 1, 2], [1, .75, 2, 3]);
        var held = first.Retain(source);
        var next = sameContext.Retain(source);
        var collision = foreign.Retain(source);
        await Assert.That(held.Identity).IsEqualTo(new KernelObjectReference(14033, (3UL << 62) | 1));
        await Assert.That(next.Identity.Key).IsEqualTo(held.Identity.Key + 1);
        await Assert.That(collision.Identity).IsEqualTo(held.Identity);
        await Assert.That(() => first.Get(collision)).Throws<ArgumentException>();
        await Assert.That(() => foreign.Destroy(held)).Throws<ArgumentException>();
        await Assert.That(() => sameContext.Get(held)).Throws<ArgumentException>();
        var copy = first.Get(held);
        await Assert.That(ReferenceEquals(source, copy)).IsFalse();
        await Assert.That(copy.ControlPoints.SequenceEqual(source.ControlPoints) && copy.Knots.SequenceEqual(source.Knots) &&
            copy.Weights.SequenceEqual(source.Weights)).IsTrue();
        await Assert.That(copy.Evaluate(.5, SplineKnotSide.Left)).IsEqualTo(new Point3d(1,0,0));
        await Assert.That(copy.Evaluate(.5)).IsEqualTo(new Point3d(2,1,0));
        var extra = new BrepInsertionCurve[64];
        Parallel.For(0, extra.Length, i => extra[i] = (i % 2 == 0 ? first : sameContext).Retain(source));
        await Assert.That(extra.Select(b => b.Identity).Distinct().Count()).IsEqualTo(extra.Length);
        await Assert.That(ReferenceEquals(first.Get(held), copy)).IsTrue();
    }

    [Test]
    public async Task Should_keep_the_curve_readable_until_destruction_finishes_and_reject_a_concurrent_destroy()
    {
        var context = new KernelGeometryContext();
        var store = new BrepInsertionCurves(context);
        var line = new LineSegment3d(default, new(3, 2, 0)).ToBSplineCurve();
        var kept = store.Retain(line);
        var temporary = store.Retain(line);
        var events = new List<(KernelNotifyOperation Operation, KernelObjectReference Caller)>();
        var user = 0;
        var system = 0;
        context.UserNotifyCallback = new Observer((op, caller) =>
        {
            events.Add((op, caller));
            if (Interlocked.Increment(ref user) != 1)
                throw new InvalidOperationException("A destruction observer ran more than once.");
            if (store.Get(temporary).Evaluate(1) != line.Evaluate(1))
                throw new InvalidOperationException("The destruction observer could not read the original curve.");
            try { store.Destroy(temporary); }
            catch (ArgumentException) { return; }
            throw new InvalidOperationException("An observer destroyed the curve a second time.");
        });
        context.SystemNotifyCallback = new Observer((_, _) => Interlocked.Increment(ref system));
        var successes = 0;
        Parallel.For(0, 16, _ =>
        {
            try { store.Destroy(temporary); Interlocked.Increment(ref successes); }
            catch (ArgumentException) { }
        });
        await Assert.That((successes, user, system)).IsEqualTo((1, 1, 1));
        await Assert.That(events.Single()).IsEqualTo((KernelNotifyOperation.Destruction, temporary.Identity));
        await Assert.That(() => store.Get(temporary)).Throws<ArgumentException>();
        await Assert.That(store.Get(kept).Evaluate(1)).IsEqualTo(line.Evaluate(1));
        await Assert.That(store.Retain(line).Identity.Key).IsGreaterThan(temporary.Identity.Key);
        context.UserNotifyCallback = new Observer((_, _) => throw new ArithmeticException());
        await Assert.That(() => store.Destroy(kept)).Throws<ArithmeticException>();
        await Assert.That(store.Get(kept).Evaluate(.5)).IsEqualTo(line.Evaluate(.5));
        context.UserNotifyCallback = null;
        store.Destroy(kept);
        await Assert.That(system).IsEqualTo(2);
        await Assert.That(() => store.Get(kept)).Throws<ArgumentException>();
    }

    private sealed class Observer(Action<KernelNotifyOperation, KernelObjectReference> action) : IKernelNotifyCallback
    {
        public bool Execute(KernelNotifyOperation operation, KernelObjectReference caller, KernelObjectReference? data1,
            KernelObjectReference? data2, KernelObjectReference? data3)
        {
            action(operation, caller);
            return false;
        }
    }
}
