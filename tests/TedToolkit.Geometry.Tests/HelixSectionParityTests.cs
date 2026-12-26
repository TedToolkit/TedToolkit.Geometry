// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Exercises doc/src/project.rs::helix_on_face and kernel-solidcore/src/iso.rs::ranges.

using TedToolkit.Geometry.Tests.OpsTests;

namespace TedToolkit.Geometry.Tests;

internal sealed class HelixSectionParityTests
{
    private static readonly BrepFaceId Wall = new(0);
    private static readonly HelixRequest Two = new(HelixInput.Turns, Turns: 2);

    [Test]
    public async Task Should_measure_a_local_generator_independently_of_the_start_angle()
    {
        var surface = SurfaceOfRevolution3d.CreateBoundedCylinder(Frame3d.Identity, 5, 10).ToBSplineSurface();
        var body = TrimmedAnalyticOffsetTests.CreateTrimmedSheet(surface, false, true, new CylinderFaceLabel(Frame3d.Identity, 5));
        // The notch lowers the top at the back. A point picked slightly off the
        // support selects the same generator, while each winding starts on +X.
        var back = Solve(body, new(-5.1, 0, 2.5));
        var side = Solve(body, new(0, 5, 2.5));
        await Assert.That(back.Start.Z).IsEqualTo(1.6).Within(1e-8);
        await Assert.That(back.End.Z).IsEqualTo(3.2).Within(1e-8);
        await Assert.That(side.End.Z).IsEqualTo(7.3).Within(1e-8);
        await Assert.That(side.Start.X).IsEqualTo(5d).Within(1e-8);
        await Assert.That(body.PlaceHelix(Wall, Two, out _)).IsEqualTo(HelixRefusal.Surface);
        await Assert.That(body.PlaceHelix(Wall, new Point3d(-5, 0, 2.5),
            new(HelixInput.Pitch, Pitch: 2), out _)).IsEqualTo(HelixRefusal.PitchPastFace);
    }

    [Test]
    public async Task Should_span_both_pieces_of_a_split_generator_in_the_transposed_chart()
    {
        var surface = SurfaceOfRevolution3d.CreateBoundedCylinder(Frame3d.Identity, 5, 10).ToBSplineSurface().SwapUV();
        var body = TrimmedAnalyticOffsetTests.CreateTrimmedSheet(surface, false, true, new CylinderFaceLabel(Frame3d.Identity, 5));
        // At V = .5, two disjoint strips occupy U = [.14,.29] and [.57,.72].
        foreach (var z in new[] { 2d, 4d, 6d })
        {
            var winding = Solve(body, new(-5, 0, z));
            await Assert.That(winding.Start.Z).IsEqualTo(1.4).Within(1e-8);
            await Assert.That(winding.End.Z).IsEqualTo(7.2).Within(1e-8);
        }
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_lift_the_rational_trim_and_choose_the_small_radius_first(bool narrowing)
    {
        var r0 = narrowing ? 4d : 2d;
        var r1 = narrowing ? 2d : 4d;
        var surface = SurfaceOfRevolution3d.CreateCone(Frame3d.Identity, r0, r1, 3).ToBSplineSurface();
        var body = TrimmedAnalyticOffsetTests.CreateTrimmedSheet(surface, true,
            label: new ConeFaceLabel(Frame3d.Identity, r0, Math.Atan2(r1 - r0, 3)));

        // At the midpoint of the quadratic bottom trim the Bernstein weights
        // are proportional to (1, 1.6, 1). The upper edge is a straight line in UV.
        var u = (.12 + 1.6 * .41 + .68) / 3.6;
        var low = (.19 + 1.6 * .11 + .22) / 3.6;
        var high = double.Lerp(.19, .72, (u - .12) / (.47 - .12));
        var domain = surface.ActiveSurfaceBounds;
        var pick = surface.Evaluate(domain.U.Evaluate(u), domain.V.Evaluate(.3));
        var winding = Solve(body, pick);
        await Assert.That(winding.Height).IsEqualTo(3 * (high - low)).Within(1e-8);
        await Assert.That(winding.Start.Z).IsEqualTo(3 * (narrowing ? high : low)).Within(1e-8);
        await Assert.That(winding.StartRadius).IsEqualTo(double.Lerp(r0, r1, narrowing ? high : low)).Within(1e-8);
    }

    [Test]
    public async Task Should_refuse_a_missing_section_or_a_lost_pick()
    {
        var surface = SurfaceOfRevolution3d.CreateBoundedCylinder(Frame3d.Identity, 5, 10).ToBSplineSurface();
        var body = TrimmedAnalyticOffsetTests.CreateTrimmedSheet(surface, false, true, new CylinderFaceLabel(Frame3d.Identity, 5));
        foreach (var point in new Point3d[] { new(0, -5, 4), new(-5, 0, 100), new(double.NaN, 0, 2) })
        {
            var refusal = body.PlaceHelix(Wall, point, Two, out var placement);
            await Assert.That(refusal).IsEqualTo(HelixRefusal.Surface);
            await Assert.That(placement).IsNull();
        }
    }

    private static HelixPlacement Solve(Brep body, Point3d point)
    {
        var refusal = body.PlaceHelix(Wall, point, Two, out var placement);
        return placement ?? throw new InvalidOperationException($"The picked generator was refused: {refusal}.");
    }
}
