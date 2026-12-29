// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays engine/tests/unit/cmd/sketch_helix_tests.rs through the managed geometry entry points.

namespace TedToolkit.Geometry.Tests;

internal sealed class HelixReplayParityTests
{
    private static readonly Point3d Pick = new(10, 0, 20);
    private static readonly HelixRequest Four = new(HelixInput.Turns, Turns: 4);

    // a_helix_follows_its_face_when_the_body_changes
    [Test]
    public async Task Should_find_the_same_bar_after_a_radius_edit_and_snap_the_pick_to_its_new_wall()
    {
        var original = BrepPrimitives.CreateCylinder(default, 10, 40);
        var edited = BrepPrimitives.CreateCylinder(default, 12, 60);
        var first = Resolve([("Bar", original)], string.Empty, Pick, Four);
        var second = Resolve([("Other", original), ("Bar", edited)], first.BodyName, first.Pick, Four);
        await Assert.That(second.BodyName).IsEqualTo("Bar");
        await Assert.That(second.Pick.OffsetFrom(new(12, 0, 20)).Length).IsLessThan(1e-8);
        await Assert.That(second.Placement.Turns).IsEqualTo(4d);
        var curve = Fit(second);
        var points = Enumerable.Range(0, 401).Select(i => curve.Evaluate(i / 400d)).ToArray();
        foreach (var point in points)
            await Assert.That(Math.Abs(double.Hypot(point.X, point.Y) - 12)).IsLessThan(60e-6);
        await Assert.That(points[0].OffsetFrom(new(12, 0, 0)).Length).IsLessThan(1e-6);
        await Assert.That(points[400].OffsetFrom(new(12, 0, 60)).Length).IsLessThan(1e-6);
        for (var turn = 1; turn < 4; turn++)
            await Assert.That(points[turn * 100].OffsetFrom(new(12, 0, turn * 15)).Length).IsLessThan(.5);
    }

    // a_plane_anywhere_along_a_long_helix_stands_square_to_it
    [Test]
    [Arguments(10d)]
    [Arguments(124d)]
    public async Task Should_stand_square_to_the_edited_winding_at_fractions_of_its_length(double turns)
    {
        var bar = BrepPrimitives.CreateCylinder(default, 10, 40);
        var binding = Resolve([("Bar", bar)], string.Empty, Pick, Four with { Turns = turns });
        var curve = Fit(binding);
        var path = new DatumCurveSpan(curve, 0, 1);
        var up = Math.Sign(binding.Placement.End.Z - binding.Placement.Start.Z);
        double[] stations = turns == 10 ? [0, .13, .5, .77, 1] : [.13];
        foreach (var t in stations)
        {
            var station = DatumCurveQueries.GetPointAtFraction(path, t);
            var plane = DatumConstruction.PlaneFromNormal(station.Point, station.Tangent);
            var (sin, cos) = Math.SinCos(Math.Tau * turns * t);
            var expected = new Point3d(10 * cos, 10 * sin * up, binding.Placement.Start.Z + 40 * t * up);
            var tangent = new Vector3d(-10 * sin, 10 * cos * up, 40 * up / (Math.Tau * turns));
            await Assert.That(plane.Origin.OffsetFrom(expected).Length).IsLessThan(1e-3);
            await Assert.That(Math.Abs(plane.ZAxis.Dot(tangent)) / tangent.Length).IsEqualTo(1d).Within(1e-6);
        }
    }

    [Test]
    public async Task Should_keep_the_first_equal_pick_and_refuse_a_nearer_cap_before_checking_the_walls()
    {
        var bar = BrepPrimitives.CreateCylinder(default, 10, 40);
        var tied = Resolve([("B", bar), ("A", bar)], string.Empty, Pick, Four);
        await Assert.That(tied.BodyName).IsEqualTo("B");
        await Assert.That(tied.Face).IsEqualTo(new BrepFaceId(0));
        var shorter = BrepPrimitives.CreateCylinder(default, 12, 20);
        await Assert.That(Brep.ReplayHelix([("Short", shorter), ("Tall", bar)], string.Empty, Pick, Four,
            out var cap)).IsEqualTo(HelixRefusal.Surface);
        await Assert.That(cap).IsNull();
        var selected = Resolve([("Short", shorter), ("Tall", bar)], "Tall", Pick, Four);
        await Assert.That(selected.Placement.Height).IsEqualTo(40d).Within(1e-8);
        await Assert.That(Brep.ReplayHelix([("Tall", bar)], "Old", Pick, Four, out _)).IsEqualTo(HelixRefusal.Surface);
        await Assert.That(Brep.ReplayHelix([("Tall", bar)], "", new(100, 0, 20), Four, out _)).IsEqualTo(HelixRefusal.Surface);
        await Assert.That(Brep.ReplayHelix([("Tall", bar)], "", Pick, Four with { Turns = 0 }, out _))
            .IsEqualTo(HelixRefusal.Turns);
    }

    [Test]
    public async Task Should_refuse_the_collapsed_station_when_a_pick_replays_behind_the_tip()
    {
        var tip = BrepPrimitives.CreateCone(Frame3d.Identity, 0, 20, 20);
        // In the axial plane, the dot product with (1, 1) is negative.
        // The closest point on the support is therefore the pole at the origin.
        var refusal = Brep.ReplayHelix([("Tip", tip)], "Tip", new(.1, 0, -.2), Four, out var result);
        var atPole = tip.PlaceHelix(new(0), default, Four, out _);
        await Assert.That(refusal).IsEqualTo(atPole);
        await Assert.That(refusal is HelixRefusal.Apex or HelixRefusal.Surface).IsTrue();
        await Assert.That(result).IsNull();
    }

    private static HelixBinding Resolve(ReadOnlySpan<(string Name, Brep Body)> bodies, string name, Point3d pick, HelixRequest request)
    {
        var failure = Brep.ReplayHelix(bodies, name, pick, request, out var value);
        return value ?? throw new InvalidOperationException($"The helix pick was refused: {failure}.");
    }

    private static BSplineCurve Fit(HelixBinding binding)
    {
        var status = binding.Placement.Fit(out var curve);
        return curve ?? throw new InvalidOperationException($"The winding fit returned {status}.");
    }
}
