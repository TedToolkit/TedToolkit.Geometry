// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays solidcore-forms/src/form_clearance/raise.rs::tests, including the
// independent clearance checks after applying the selected displacements.

using System.Collections.Immutable;

namespace TedToolkit.Geometry.Tests;

internal sealed class FormClearanceRaiseParityTests
{
    private const double Tolerance = .005;

    [Test]
    public async Task Should_lift_the_flat_panel_by_the_missing_distance_and_stop_at_an_unreachable_station()
    {
        var plate = Box(new(-50, -50, -20), 100, 100, 20);
        var low = Panel(.7);
        var all = Enumerable.Range(0, low.Faces.Length).ToArray();
        var up = Directions(low);
        var looks = FormTargetPull.MaximumClearanceLooks;
        var found = FormTargetPull.FindClearanceRaises(plate, low, all, 1, Tolerance, up, 5, ref looks);
        await Assert.That(found.Enough).IsTrue();
        await Assert.That(found.Raises.Length).IsEqualTo(25);
        await Assert.That(found.Raises.All(r => r is >= .2 and < .45)).IsTrue();

        var lifted = Apply(low, up, found.Raises);
        var proof = FormTargetPull.CheckClearance(plate, lifted, all, 1, Tolerance, ref looks);
        await Assert.That(proof.Answer).IsEqualTo(FormClearanceAnswer.Kept);
        var capped = FormTargetPull.FindClearanceRaises(plate, low, all, 1, Tolerance, up, .1, ref looks);
        await Assert.That(capped.Enough).IsFalse();
        await Assert.That(capped.Raises.Length).IsEqualTo(25);
        await Assert.That(capped.Raises.All(r => r is >= 0 and <= .1)).IsTrue();

        // Lifting just one corner cannot raise the opposite side.
        var corner = FormTargetPull.FindClearanceRaises(plate, low, all, 1, Tolerance, up[..1], 5, ref looks);
        await Assert.That(corner.Enough).IsFalse();
        await Assert.That(corner.Rounds).IsEqualTo(1);
        await Assert.That(corner.Raises.Single()).IsEqualTo(0d);
        var few = 20;
        var limited = FormTargetPull.FindClearanceRaises(plate, low, all, 1, Tolerance, up, 5, ref few);
        await Assert.That(few is >= 10 and < 20).IsTrue();
        await Assert.That(limited.Enough).IsFalse();
        await Assert.That(limited.Raises.Length).IsEqualTo(25);
    }

    [Test]
    public async Task Should_clear_all_box_corners_with_a_radial_raise_and_retain_a_near_contact()
    {
        var box = Box(new(-10, -10, -10), 20, 20, 20);
        var ball = Cage(FormCagePrimitive.Quadball, 30, 4);
        var all = Enumerable.Range(0, ball.Faces.Length).ToArray();
        var looks = FormTargetPull.MaximumClearanceLooks;
        var original = FormTargetPull.CheckClearance(box, ball, all, 1, Tolerance, ref looks);
        await Assert.That(original.Answer).IsEqualTo(FormClearanceAnswer.Broken);

        var radial = Directions(ball, radial: true);
        var found = FormTargetPull.FindClearanceRaises(box, ball, all, 1, Tolerance, radial, 12, ref looks);
        await Assert.That(found.Enough).IsTrue();
        await Assert.That(found.Raises.Length).IsEqualTo(98);
        await Assert.That(found.Raises.All(r => r is >= 0 and <= 12)).IsTrue();
        var lifted = Apply(ball, radial, found.Raises);
        var proof = FormTargetPull.CheckClearance(box, lifted, all, 1, Tolerance, ref looks);
        await Assert.That(proof.Answer).IsEqualTo(FormClearanceAnswer.Kept);
        var witness = proof.Least ?? throw new InvalidOperationException("Expected a measured point on the raised ball.");
        await Assert.That(witness.Distance).IsLessThan(1.02);
    }

    [Test]
    public async Task Should_add_repeated_contributions_to_one_control_and_share_the_load_between_equal_raises()
    {
        var plate = Box(new(-50, -50, -20), 100, 100, 20);
        var low = Panel(.7);
        // Each raise translates the entire surface by one unit. The first
        // lists each control twice and the second lists each control once.
        var halves = ImmutableArray.CreateBuilder<FormControlDisplacement>();
        var whole = ImmutableArray.CreateBuilder<FormControlDisplacement>();
        for (var i = 0; i < low.Controls.Length; i++)
        {
            halves.Add(new(i, new(0, 0, .5)));
            halves.Add(new(i, new(0, 0, .5)));
            whole.Add(new(i, new(0, 0, 1)));
        }
        ImmutableArray<FormControlDisplacement>[] linked = [halves.ToImmutable(), whole.ToImmutable()];
        var looks = FormTargetPull.MaximumClearanceLooks;
        var found = FormTargetPull.FindClearanceRaises(plate, low, [5, 5], 1, Tolerance, linked, .2, ref looks);
        await Assert.That(found.Enough).IsTrue();
        // Aim plus twice a tenth of the tolerance, divided equally.
        await Assert.That(found.Raises.Length).IsEqualTo(2);
        await Assert.That(found.Raises[0]).IsEqualTo(.1505).Within(1e-8);
        await Assert.That(found.Raises[1]).IsEqualTo(.1505).Within(1e-8);
        var proof = FormTargetPull.CheckClearance(plate, Apply(low, linked, found.Raises), [5], 1, Tolerance, ref looks);
        await Assert.That(proof.Answer).IsEqualTo(FormClearanceAnswer.Kept);
    }

    [Test]
    public async Task Should_refuse_invalid_raises_and_faces_before_an_early_sheet_answer_and_honour_cancellation()
    {
        var unit = BrepPrimitives.CreateBox(Frame3d.Identity, 1, 1, 1);
        var flat = Panel(0, 2);
        var looks = FormTargetPull.MaximumClearanceLooks;
        ImmutableArray<FormControlDisplacement>[] one = [[new(0, new(0, 0, 1))]];
        await Assert.That(() => FormTargetPull.FindClearanceRaises(unit, flat, [0], 1, Tolerance,
            [[new(99, new(0, 0, 1))]], 1, ref looks)).Throws<ArgumentException>();
        await Assert.That(() => FormTargetPull.FindClearanceRaises(unit, flat, [0], 1, Tolerance,
            [[new(0, new(0, 0, double.NaN))]], 1, ref looks)).Throws<ArgumentException>();
        foreach (var cap in new[] { -1, double.NaN, double.PositiveInfinity })
            await Assert.That(() => FormTargetPull.FindClearanceRaises(unit, flat, [0], 1, Tolerance, one, cap, ref looks))
                .Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => FormTargetPull.FindClearanceRaises(unit, flat, [0], 1, Tolerance, one, 1, ref looks,
            [new(new(0, 1), double.NaN)])).Throws<ArgumentException>();
        var corners = new double[flat.Controls.Length];
        corners[0] = 11;
        await Assert.That(() => FormTargetPull.FindClearanceRaises(unit, flat, [0], 1, Tolerance, one, 1, ref looks,
            cornerSharpness: corners)).Throws<ArgumentException>();
        await Assert.That(() => FormTargetPull.FindClearanceRaises(unit, flat, [0], 1, Tolerance, one, 1, ref looks,
            cancellationToken: new(true))).Throws<OperationCanceledException>();

        var sheet = BrepPrimitives.CreateSurfaceSheet(new BSplineSurface(1, 1,
            [new(-50, -50, 0), new(-50, 50, 0), new(50, -50, 0), new(50, 50, 0)], [0, 0, 1, 1], [0, 0, 1, 1]));
        var absent = FormTargetPull.FindClearanceRaises(sheet, flat, [0], 0, Tolerance, one, 1, ref looks);
        await Assert.That(absent.Enough).IsFalse();
        await Assert.That(absent.Raises.Single()).IsEqualTo(0d);
        await Assert.That(absent.Rounds).IsEqualTo(0);
        await Assert.That(() => FormTargetPull.FindClearanceRaises(sheet, flat, [99], 0, Tolerance, one, 1, ref looks))
            .Throws<ArgumentOutOfRangeException>();
        await Assert.That(looks).IsEqualTo(FormTargetPull.MaximumClearanceLooks);
    }

    private static FormControlCage3d Cage(FormCagePrimitive kind, double size, int spans)
    {
        if (!FormControlCage3d.TryCreatePrimitive(kind, new(new(size, size, size), (spans, spans, spans)), out var cage))
            throw new InvalidOperationException("Expected the authored primitive cage.");
        return cage;
    }

    private static FormControlCage3d Panel(double z, int spans = 4)
    {
        var flat = Cage(FormCagePrimitive.Plane, 40, spans);
        var points = flat.Controls.ToArray();
        for (var i = 0; i < points.Length; i++)
            points[i] = points[i] with { Z = z };
        return new(points, flat.Faces);
    }

    private static Brep Box(Point3d corner, double x, double y, double z) =>
        BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(corner.X, corner.Y, corner.Z)), x, y, z);

    private static ImmutableArray<FormControlDisplacement>[] Directions(FormControlCage3d cage, bool radial = false)
    {
        var rows = new ImmutableArray<FormControlDisplacement>[cage.Controls.Length];
        for (var i = 0; i < rows.Length; i++)
        {
            var p = cage.Controls[i];
            var length = Math.Sqrt(p.X * p.X + p.Y * p.Y + p.Z * p.Z);
            var direction = radial ? new Vector3d(p.X / length, p.Y / length, p.Z / length) : new Vector3d(0, 0, 1);
            rows[i] = [new(i, direction)];
        }
        return rows;
    }

    private static FormControlCage3d Apply(FormControlCage3d cage, ImmutableArray<FormControlDisplacement>[] rows,
        ImmutableArray<double> raises)
    {
        var points = cage.Controls.ToArray();
        for (var k = 0; k < rows.Length; k++)
        foreach (var move in rows[k])
        {
            var p = points[move.Index];
            var by = move.Offset;
            points[move.Index] = new(p.X + by.X * raises[k], p.Y + by.Y * raises[k], p.Z + by.Z * raises[k]);
        }
        return new(points, cage.Faces);
    }
}
