// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays mass/integrator/properties.rs::a_work_budget_spent_in_the_turned_pass_stops_the_measure
// and a_shelled_box_is_measured_in_one_pass_square_or_turned.

namespace TedToolkit.Geometry.Tests;

internal sealed class TurnedMassBudgetTests
{
    private const double Accuracy = 1e-8;
    private static readonly Transform3d AboutX = new(default, new(1, 0, 0), new(0, .6, -.8), new(0, .8, .6));

    [Test]
    [Arguments(0)]
    [Arguments(1)]
    public async Task Should_use_no_turned_pass_for_the_shell_in_either_orientation(int turn)
    {
        var frame = Frame3d.Identity.Translate(new(-30, -35, 10));
        var outer = BrepPrimitives.CreateBox(frame, 200, 400, 300);
        var inner = BrepPrimitives.CreateBox(frame.Translate(new(.5, .5, .5)), 199, 399, 299);
        var shell = Brep.Boolean(outer, inner, BrepBooleanOperation.Difference);
        if (turn != 0)
            shell = shell.Transform(AboutX);
        var work = new BrepMassWork();
        var measured = shell.TryGetMassProperties(1, default, out var mass, Accuracy, work);
        await Assert.That(measured).IsTrue();
        await Assert.That(work.TurnedPasses).IsEqualTo(0L);
        await Assert.That(work.Polls).IsGreaterThan(0L);
        const double exact = 200d * 400 * 300 - 199d * 399 * 299;
        await Assert.That(Math.Abs(mass.Volume - exact)).IsLessThanOrEqualTo(1e-6 * exact);
    }

    [Test]
    public async Task Should_report_exhaustion_at_the_last_poll_of_the_turned_tube()
    {
        var frame = Frame3d.Identity.Translate(new(5, -3, 2));
        var outer = BrepPrimitives.CreateCylinder(frame, 1000, 10);
        var bore = BrepPrimitives.CreateCylinder(frame.Translate(new(0, 0, -1)), 999.99, 12);
        var tube = Brep.Boolean(outer, bore, BrepBooleanOperation.Difference).Transform(AboutX);
        var all = new BrepMassWork();
        var measured = tube.TryGetMassProperties(1, default, out var mass, Accuracy, all);
        await Assert.That(measured).IsTrue();
        await Assert.That(all.TurnedPasses).IsEqualTo(1L);
        await Assert.That(all.Polls).IsGreaterThan(1L);
        var exact = Math.PI * (1000d * 1000 - 999.99 * 999.99) * 10;
        await Assert.That(Math.Abs(mass.Volume - exact)).IsLessThanOrEqualTo(1e-6 * exact);

        // Charge every piece in the same order. The optional pass must not
        // publish the old total when its very last integration poll fails.
        var spent = new BrepMassWork(all.Polls - 1);
        var stopped = mass;
        await Assert.That(() => tube.TryGetMassProperties(1, default, out stopped, Accuracy, spent))
            .Throws<BrepMassWorkLimitException>();
        await Assert.That(spent.Polls).IsEqualTo(all.Polls);
        await Assert.That(spent.TurnedPasses).IsEqualTo(1L);
        await Assert.That(stopped).IsEqualTo(default(BrepMassProperties));

        var enough = new BrepMassWork(all.Polls);
        var repeated = tube.TryGetMassProperties(1, default, out var replay, Accuracy, enough);
        await Assert.That(repeated).IsTrue();
        await Assert.That(replay).IsEqualTo(mass);
        await Assert.That(enough.Polls).IsEqualTo(all.Polls);
        await Assert.That(enough.TurnedPasses).IsEqualTo(1L);
    }

    [Test]
    public async Task Should_preserve_a_caller_stop_and_keep_an_unrelated_measure_independent()
    {
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 2, 3, 4);
        var empty = new BrepMassWork(0);
        await Assert.That(() => box.TryGetMassProperties(1, default, out _, Accuracy, empty))
            .Throws<BrepMassWorkLimitException>();
        await Assert.That(empty.Polls).IsEqualTo(1L);
        await Assert.That(empty.TurnedPasses).IsEqualTo(0L);
        var cancelled = new BrepMassWork(0);
        await Assert.That(() => box.TryGetMassProperties(1, default, out _, Accuracy, cancelled, new CancellationToken(true)))
            .Throws<OperationCanceledException>();
        await Assert.That(cancelled.TurnedPasses).IsEqualTo(0L);
        var available = box.TryGetMassProperties(1, default, out var answer, Accuracy);
        await Assert.That(available).IsTrue();
        await Assert.That(answer.Volume).IsEqualTo(24d).Within(1e-9);
    }
}
