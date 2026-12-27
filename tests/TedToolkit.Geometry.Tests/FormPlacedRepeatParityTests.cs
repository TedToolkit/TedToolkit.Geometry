// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays engine/src/cmd/forms_prototype.rs::make_circular_reads_axes_of_a_moved_component_where_they_are_shown.

namespace TedToolkit.Geometry.Tests;

internal sealed class FormPlacedRepeatParityTests
{
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_repair_six_stations_around_the_displayed_shaft_and_keep_the_saved_net_local(bool tipped)
    {
        if (!FormControlCage3d.TryCreatePrimitive(FormCagePrimitive.Tube, new(new(40, 40, 30), (2, 2, 1), 20, 12), out var tube) ||
            !Frame3d.TryCreate(new(80, 20, 5), new(0, 1, 0), tipped ? new(0, 0, 1) : new(-1, 0, 0), out var frame))
            throw new InvalidOperationException("Expected the moved tube.");
        var pulled = tube.Controls.ToArray();
        var selected = Array.FindIndex(pulled, p => p.X > 15 && Math.Abs(p.Y) < 1e-9);
        var changed = 0;
        for (var i = 0; i < pulled.Length; i++)
        {
            if (Math.Abs(pulled[i].X) >= 1e-9 || pulled[i].Y <= 1)
                continue;
            var shown = frame.ToWorld(pulled[i]);
            pulled[i] = frame.ToLocal(shown.Along(frame.XAxis, 3));
            changed++;
        }
        await Assert.That(changed).IsEqualTo(6);
        var input = new FormControlCage3d(pulled, tube.Faces);
        foreach (var sense in new[] { 1, -1 })
        {
            var along = frame.ZAxis.Scale(sense);
            // A round face or a named spindle may give another station on the same line.
            var station = frame.Origin.Along(along, 10);
            var status = FormCircularSymmetry3d.ProjectPlaced(input, frame, station, along, 8, out var edit,
                out _, selected);
            await Assert.That(status).IsEqualTo(FormCircularProjectionStatus.Success);
            var result = edit ?? throw new InvalidOperationException("Expected the authored sector.");
            await Assert.That(result.Report.Moved).IsEqualTo(6);
            await Assert.That(result.Symmetry.Point.OffsetFrom(default).Length).IsLessThan(1e-9);
            await Assert.That(result.Symmetry.Direction.Z).IsEqualTo((double)sense).Within(1e-12);
            for (var id = 0; id < pulled.Length; id++)
            {
                var placed = frame.ToWorld(result.Cage.Controls[id]);
                await Assert.That(placed.OffsetFrom(frame.ToWorld(tube.Controls[id])).Length).IsLessThan(1e-9);
            }
        }
        await Assert.That(input.Controls.SequenceEqual(pulled)).IsTrue();
        var invalid = FormCircularSymmetry3d.ProjectPlaced(input, frame, frame.Origin, default, 8,
            out var rejected, out _, selected);
        await Assert.That(invalid).IsEqualTo(FormCircularProjectionStatus.InvalidInput);
        await Assert.That(rejected).IsNull();
    }
}
