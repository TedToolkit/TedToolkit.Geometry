// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays SolidCore offset/offset_executive/reach.rs::a_circle_about_a_cones_axis_is_bounded_in_closed_form.

namespace TedToolkit.Geometry.Tests;

internal sealed class CoaxialRimReachParityTests
{
    /// <summary>Checks the offset bounds and transverse status of each disk against its new wall.</summary>
    [Test]
    [Arguments(1d, 0d)]
    [Arguments(.5, 0d)]
    [Arguments(2.5, 0d)]
    [Arguments(1d, .1)]
    [Arguments(1d, -.2)]
    public async Task Should_bound_the_entire_rim_from_either_face_side(double radius, double slope)
    {
        var body = BrepPrimitives.CreateCylinder(Frame3d.Identity, 1, 2);
        var wall = new BrepFaceId(0);
        foreach (var sign in new[] { 1, -1 })
        {
            var frame = Frame3d.Identity;
            if (sign < 0 && !Frame3d.TryCreate(default, new(1, 0, 0), new(0, -1, 0), out frame))
                throw new InvalidOperationException("A reversed axial frame must be constructible.");
            ISurface3d replacement = slope == 0 ? new CylinderSurface3d(frame, radius)
                : new ConeSurface3d(frame, radius, Math.Atan(slope * sign));
            foreach (var cap in new[] { 1, 2 })
            {
                var z = cap == 1 ? 0d : 2d;
                var id = new BrepFaceId(cap);
                var expectedShift = Math.Abs(1 - (radius + slope * z)) / Math.Sqrt(1 + slope * slope);
                foreach (var station in new[] { 0d, 2d, .5, -.3, 3d })
                {
                    var plane = new PlanarSurface3d(new(0, 0, station), new(1, 0, 0), new(0, sign, 0));
                    var result = body.GetLocalOffsetReach(new(id, sign < 0), [new(wall, replacement)],
                        retainedSupports: [new(id, plane)]) ?? throw new InvalidOperationException("Missing wall neighbor.");
                    var expectedReach = double.Hypot(station - z, radius + slope * station - 1);
                    await Assert.That(Math.Abs(result.Reach - expectedReach)).IsLessThan(1e-10);
                    await Assert.That(Math.Abs(result.Shift - expectedShift)).IsLessThan(1e-10);
                    await Assert.That(result.CrossingEdges.Length).IsEqualTo(1);
                    await Assert.That(result.ApartEdges.IsEmpty).IsTrue();
                }
            }
        }
    }

    /// <summary>Encloses a reversed authored subarc in both coordinates and bounds every sampled section.</summary>
    [Test]
    public async Task Should_enclose_the_trimmed_section_including_its_two_ends()
    {
        var circle = new Circle3d(Frame3d.Identity, 1).ToBSplineCurve();
        var width = circle.DomainEnd - circle.DomainStart;
        var arc = circle.Extract(new(circle.DomainStart + .17 * width, circle.DomainStart + .82 * width)).Reverse();
        var section = Brep.CoaxialRim.Read(arc, new OffsetSectionGeometry.AxialSupport(Frame3d.Identity, 1, -.5),
            1e-5, default) ?? throw new InvalidOperationException("The trimmed circle must retain its section.");
        var meeting = section.Meet(new Plane3d(new(0, 0, .5), new(0, 0, -1))) ??
            throw new InvalidOperationException("The cap must cut the positive nappe.");
        for (var i = 0; i <= 64; i++)
        {
            var point = arc.Evaluate(double.Lerp(arc.DomainStart, arc.DomainEnd, i / 64d));
            var radial = double.Hypot(point.X, point.Y);
            await Assert.That(section.Radius.Low <= radial && radial <= section.Radius.High).IsTrue();
            await Assert.That(section.Height.Low <= point.Z && point.Z <= section.Height.High).IsTrue();
            await Assert.That(double.Hypot(.5 - point.Z, .75 - radial) <= meeting.Reach).IsTrue();
        }
    }

    /// <summary>Requires a coaxial rim and a transverse cap strictly on the positive nappe.</summary>
    [Test]
    public async Task Should_defer_tilted_displaced_and_apex_sections_to_the_general_solver()
    {
        var wall = new OffsetSectionGeometry.AxialSupport(Frame3d.Identity, 1, -.5);
        var circle = new Circle3d(Frame3d.Identity, 1).ToBSplineCurve();
        var rim = Brep.CoaxialRim.Read(circle, wall, 1e-5, default) ??
            throw new InvalidOperationException("The unchanged circle must retain its section.");
        await Assert.That(rim.Meet(new Plane3d(new(0, 0, 2), new(0, 0, 1))).HasValue).IsFalse();
        await Assert.That(rim.Meet(new Plane3d(new(0, 0, 3), new(0, 0, 1))).HasValue).IsFalse();
        await Assert.That(rim.Meet(new Plane3d(new(0, 0, .5), new(.6, 0, .8))).HasValue).IsFalse();
        var displaced = wall with { Frame = Frame3d.Identity.Translate(new(.25, 0, 0)) };
        await Assert.That(Brep.CoaxialRim.Read(circle, displaced, 1e-5, default).HasValue).IsFalse();

        // Same endpoints and weight as the exact quarter, with a changed middle control.
        var weight = Math.Sqrt(.5);
        foreach (var middle in new[] { new Point3d(1.001, 1, 0), new Point3d(1, 1, .001) })
        {
            var bowed = new BSplineCurve(2, [new(1, 0, 0), middle, new(0, 1, 0)], [0, 0, 0, 1, 1, 1], [1, weight, 1]);
            await Assert.That(Brep.CoaxialRim.Read(bowed, wall, 1e-5, default).HasValue).IsFalse();
        }
    }
}
