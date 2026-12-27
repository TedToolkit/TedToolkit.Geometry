// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays feature-forms/src/edit.rs::smooth_g2_match_uses_a_noneditable_quadratic_ring_and_checks_the_fitted_surface_jets.
// The controls below isolate the evaluator after order and opening selection.

namespace TedToolkit.Geometry.Tests;

internal sealed class FormMatchedSmoothParityTests
{
    [Test]
    public async Task Should_keep_the_open_cylinder_stations_and_their_order_without_exposing_the_32_new_points()
    {
        var cage = OpenCylinder(4);
        var source = cage.Controls.ToArray();
        var rim = source.Select((p, i) => (p, i)).Where(pair => pair.p.Z == 1).ToArray();
        await Assert.That(rim.Length).IsEqualTo(32);
        // Along a regular ring the cubic limit mask takes [1,4,1]/6.
        // Each authored row has the same radius and constant axial pitch.
        var contraction = (2 + Math.Cos(Math.Tau / 32)) / 3;
        foreach (var levels in new[] { 0, 2 })
        {
            await Assert.That(cage.TryReadG2LimitPoints(levels, out var displayed)).IsTrue();
            await Assert.That(displayed.Length).IsEqualTo(source.Length);
            foreach (var (p, id) in rim)
            {
                await Near(displayed[id].X, p.X * contraction);
                await Near(displayed[id].Y, p.Y * contraction);
                await Near(displayed[id].Z, 1);
            }
        }
        await Assert.That(cage.Controls.SequenceEqual(source)).IsTrue();
        await Assert.That(cage.TryFitG2SmoothSelection([source.Length], 0, out _)).IsFalse();
    }

    [Test]
    public async Task Should_continue_the_second_difference_and_recompute_the_extra_row_for_every_editable_column()
    {
        var net = Bowl();
        // The three rows at Z = 0,1,4 continue at 9. The new rim station
        // therefore has Z=(1 + 4*4 + 9)/6 rather than the open value 4.
        if (!CatmullClarkSubdivision3d.TryEvaluateLimitVertices(net, out var plain))
            throw new InvalidOperationException("Missing reference stations.");
        await Near(plain[17].Z, 4);
        foreach (var levels in new[] { 0, 1, 2 })
        {
            var before = Read(net, levels);
            await Near(before[17].Z, 13d / 3);
            await Near(before[9].Z, 4d / 3);
            // The regular transverse mask sees the rim with coefficient
            // (4 + 3)/6. The other two rows see (1 - 3)/6 and 1/6.
            // The station's own axial column has coefficient 4/6.
            foreach (var (index, response) in new[] { (17, 7d / 9), (9, -2d / 9), (1, 1d / 9) })
            {
                var controls = net.Controls.ToArray();
                controls[index] = controls[index] with { Z = controls[index].Z + 1 };
                var displaced = Read(new(controls, net.Faces), levels);
                await Near(displaced[17].Z - before[17].Z, response);
            }
        }
    }

    [Test]
    public async Task Should_slide_on_the_editable_rim_and_solve_with_the_continuation_attached_to_its_basis()
    {
        var cage = Bowl();
        foreach (var levels in new[] { 0, 2 })
        {
            var before = Read(cage, levels);
            // The neighbours lie at (-7/3,-2.5) and (8/3,-2.5).
            // The authored rim edge at 17 slides to the arc-length midpoint.
            await Near(before[17].X, 2d / 3);
            await Near(before[17].Y, -3);
            var fraction = (1 - Math.Sqrt(17d / 37)) / 2;
            await Assert.That(cage.TryFitG2SmoothSelection([17], levels, out var moves, strength: 1)).IsTrue();
            var edit = moves.Single();
            await Assert.That(edit.Index).IsEqualTo(17);
            await Near(edit.Position.X, 1 - 3 * fraction * 9 / 7);
            await Near(edit.Position.Y, -3 + .5 * fraction * 9 / 7);
            await Near(edit.Position.Z, 4);
            var controls = cage.Controls.ToArray();
            controls[17] = edit.Position;
            var after = Read(new(controls, cage.Faces), levels);
            await Near(after[17].X, 2d / 3 - 3 * fraction);
            await Near(after[17].Y, -3 + .5 * fraction);
            await Near(after[17].Z, before[17].Z);

            // A simultaneous full step at an inside station uses the
            // authored four neighbours, including the continued rim limit.
            await Assert.That(cage.TryFitG2SmoothSelection([9], levels, out var inner, strength: 1)).IsTrue();
            var shift = inner.Single();
            await Assert.That(shift.Index).IsEqualTo(9);
            var expected = (before[1].Z + before[8].Z + before[10].Z + before[17].Z) / 4;
            controls = cage.Controls.ToArray();
            controls[9] = shift.Position;
            await Near(Read(new(controls, cage.Faces), levels)[9].Z, expected);
        }
    }

    [Test]
    public async Task Should_use_the_open_mask_only_for_a_permanently_pinned_boundary_corner()
    {
        var sheet = Primitive(FormCagePrimitive.Plane, (2, 2, 1));
        await Assert.That(sheet.TryReadG2LimitPoints(0, out var refused)).IsFalse();
        await Assert.That(refused.Length).IsEqualTo(0);
        var pins = new double[sheet.Controls.Length];
        pins[0] = 9;
        await Assert.That(sheet.TryReadG2LimitPoints(0, out _, cornerSharpness: pins)).IsFalse();
        pins[0] = 10;
        await Assert.That(sheet.TryReadG2LimitPoints(1, out var clamped, cornerSharpness: pins)).IsTrue();
        await Assert.That(clamped[0]).IsEqualTo(sheet.Controls[0]);

        var cage = Bowl();
        pins = new double[cage.Controls.Length];
        pins[17] = 10;
        await Assert.That(cage.TryReadG2LimitPoints(0, out var limits, cornerSharpness: pins)).IsTrue();
        await Near(limits[18].Z, 4);
        await Assert.That(cage.TryFitG2SmoothSelection([17], 0, out _, cornerSharpness: pins)).IsFalse();
        await Assert.That(cage.TryFitG2SmoothSelection([9], 0, out var solved, cornerSharpness: pins)).IsTrue();
        await Assert.That(cage.TryFitSmoothSelection([9], 0, true, out var open, cornerSharpness: pins)).IsTrue();
        await Assert.That(solved.SequenceEqual(open)).IsTrue();
    }

    [Test]
    public async Task Should_refuse_two_openings_incomplete_rows_and_bad_constraints_without_leaking_ghosts()
    {
        var cage = Bowl();
        var points = cage.Controls.ToArray();
        var two = new FormControlCage3d(points[..24], cage.Faces[..16]);
        // Keep the bottom cap and the first strip. The rim is only one
        // ordinary row away from the centre fan. Remap the cap hub as well.
        var shallowControls = points[..16].Append(points[24]).ToArray();
        var shallowFaces = cage.Faces[..8].ToArray().Concat(cage.Faces[16..].ToArray()
            .Select(f => new CageQuad(16, f.B, f.C, f.D))).ToArray();
        var shallow = new FormControlCage3d(shallowControls, shallowFaces);
        await Assert.That(shallow.Faces.Length).IsEqualTo(12);
        await Assert.That(shallow.Controls.Length).IsEqualTo(17);
        var box = Primitive(FormCagePrimitive.Box, (1, 1, 1));
        foreach (var invalid in new[] { box, two, shallow })
        {
            await Assert.That(invalid.TryReadG2LimitPoints(0, out _)).IsFalse();
            await Assert.That(invalid.TryFitG2SmoothSelection([9], 0, out var rejected)).IsFalse();
            await Assert.That(rejected.Length).IsEqualTo(0);
        }

        await Assert.That(cage.TryFitG2SmoothSelection([17], 0, out _, frozen: [17])).IsFalse();
        await Assert.That(cage.TryFitG2SmoothSelection([17], 0, out _, frozen: [5, 5])).IsFalse();
        await Assert.That(cage.TryFitG2SmoothSelection([17, 17], 0, out _)).IsFalse();
        await Assert.That(cage.TryFitG2SmoothSelection([17], 0, out _, frozen: [25])).IsFalse();
        await Assert.That(cage.TryFitG2SmoothSelection([17], 0, out _, [double.NaN])).IsFalse();
        await Assert.That(cage.TryReadG2LimitPoints(0, out _, cornerSharpness: [10])).IsFalse();
        await Assert.That(cage.TryReadG2LimitPoints(0, out _, [new(new(17, 25), 1)])).IsFalse();
        await Assert.That(cage.TryReadG2LimitPoints(0, out _, [new(new(1, 2), 1), new(new(2, 1), 2)])).IsFalse();

        points[17] = points[17] with { Z = 40_000 };
        await Assert.That(new FormControlCage3d(points, cage.Faces).TryReadG2LimitPoints(0, out _)).IsFalse();
    }

    [Test]
    public async Task Should_count_the_opening_before_the_pinned_branch_and_charge_the_actual_expanded_preview()
    {
        // Author the 17-span sheet directly. The preset segment limit is
        // independent of the matched opening's 64-station guard.
        var controls = Enumerable.Range(0, 18 * 18).Select(i => new Point3d(i % 18, i / 18, 0)).ToArray();
        var quads = new CageQuad[17 * 17];
        for (var row = 0; row < 17; row++)
            for (var col = 0; col < 17; col++)
            {
                var i = row * 18 + col;
                quads[row * 17 + col] = new(i, i + 1, i + 19, i + 18);
            }
        var large = new FormControlCage3d(controls, quads);
        await Assert.That(large.Faces.Length).IsEqualTo(289);
        var corners = new double[large.Controls.Length];
        corners[0] = 10;
        await Assert.That(large.TryReadG2LimitPoints(0, out _, cornerSharpness: corners)).IsFalse();
        var full = OpenCylinder(8);
        // 64 stations and 448 authored quads at level 3 would fit, while
        // 512 evaluator quads at that level need 32768 preview faces.
        await Assert.That(full.Faces.Length).IsEqualTo(448);
        await Assert.That(full.TryReadG2LimitPoints(0, out var supported)).IsTrue();
        await Assert.That(supported.Length).IsEqualTo(full.Controls.Length);
        await Assert.That(full.TryReadG2LimitPoints(3, out _)).IsFalse();
        var pin = new double[full.Controls.Length];
        pin[Array.FindIndex(full.Controls.ToArray(), p => p.Z == 1)] = 10;
        await Assert.That(full.TryReadG2LimitPoints(3, out _, cornerSharpness: pin)).IsTrue();
        await Assert.That(full.TryReadG2LimitPoints(5, out _)).IsFalse();
    }

    private static Point3d[] Read(FormControlCage3d cage, int levels) =>
        cage.TryReadG2LimitPoints(levels, out var points) ? points : throw new InvalidOperationException("Missing G2 stations.");

    private static FormControlCage3d Primitive(FormCagePrimitive kind, (int, int, int) counts) =>
        FormControlCage3d.TryCreatePrimitive(kind, new(new(2, 2, 2), counts), out var cage)
            ? cage : throw new InvalidOperationException("Primitive not available.");

    private static FormControlCage3d OpenCylinder(int around)
    {
        var cap = Primitive(FormCagePrimitive.Cylinder, (around, 3, 1));
        var points = cap.Controls.ToArray();
        var faces = cap.Faces.ToArray().Where(f => points[f.A].Z != 1 || points[f.B].Z != 1 ||
            points[f.C].Z != 1 || points[f.D].Z != 1).ToArray();
        var used = faces.SelectMany(f => new[] { f.A, f.B, f.C, f.D }).Distinct().Order().ToArray();
        var map = new int[points.Length];
        for (var i = 0; i < used.Length; i++)
            map[used[i]] = i;
        return new(used.Select(id => points[id]).ToArray(), faces.Select(f =>
            new CageQuad(map[f.A], map[f.B], map[f.C], map[f.D])).ToArray());
    }

    // Four base quads under three eight-point rows at 0, 1 and 4.
    // The off-centre station 1 gives a measurable slide on the southern edge.
    private static FormControlCage3d Bowl()
    {
        (double X, double Y)[] row = [(-3, -3), (1, -3), (3, -3), (3, 0), (3, 3), (0, 3), (-3, 3), (-3, 0)];
        var points = new List<Point3d>();
        var faces = new List<CageQuad>();
        foreach (var z in new[] { 0, 1, 4 })
            foreach (var (x, y) in row)
                points.Add(new(x, y, z));
        points.Add(default);
        for (var i = 0; i < 16; i++)
            faces.Add(new(i, i - i % 8 + (i + 1) % 8, i - i % 8 + (i + 1) % 8 + 8, i + 8));
        for (var i = 0; i < 8; i += 2)
            faces.Add(new(24, i + 1, i, (i + 7) % 8));
        return new(points.ToArray(), faces.ToArray());
    }

    private static async Task Near(double actual, double expected) =>
        await Assert.That(actual).IsEqualTo(expected).Within(1e-10);
}
